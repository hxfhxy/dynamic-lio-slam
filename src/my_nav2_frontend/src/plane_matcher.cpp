#include "my_nav2_frontend/plane_matcher.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

#include <Eigen/Eigenvalues>
#include <small_gicp/pcl/pcl_point_traits.hpp>
#include <small_gicp/ann/kdtree.hpp>
#ifdef _OPENMP
#include <small_gicp/ann/kdtree_omp.hpp>
#endif

namespace my_nav2_frontend
{
namespace
{
struct Key3
{
  int64_t x, y, z;
  bool operator==(const Key3 & o) const {return x == o.x && y == o.y && z == o.z;}
};

struct Key3Hash
{
  size_t operator()(const Key3 & k) const
  {
    size_t h = std::hash<int64_t>{}(k.x);
    h ^= std::hash<int64_t>{}(k.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
    h ^= std::hash<int64_t>{}(k.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};
bool hasRobustIntensityVariation(
  std::vector<double> & valid_values, size_t total_finite_xyz)
{
  if (total_finite_xyz == 0 || valid_values.size() < 16u ||
    valid_values.size() * 4u < total_finite_xyz)
  {
    return false;
  }
  const size_t n = valid_values.size();
  const size_t lo_idx = n / 20u;
  const size_t hi_idx = n - 1u - lo_idx;
  std::nth_element(valid_values.begin(), valid_values.begin() + lo_idx, valid_values.end());
  const double p05 = valid_values[lo_idx];
  std::nth_element(valid_values.begin() + lo_idx, valid_values.begin() + hi_idx, valid_values.end());
  const double p95 = valid_values[hi_idx];
  return std::isfinite(p05) && std::isfinite(p95) && (p95 - p05) >= 1e-3;
}
}  // namespace

bool applySmoothHighPassIntensity(KeyframeSubmap::Cloud & cloud, double cell_size)
{
  if (cloud.empty() || !std::isfinite(cell_size) || cell_size <= 0.0) {return false;}
  std::vector<double> valid_values;
  valid_values.reserve(cloud.size());
  size_t finite_xyz = 0;
  for (const auto & p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {continue;}
    ++finite_xyz;
    if (std::isfinite(p.intensity)) {
      valid_values.push_back(static_cast<double>(p.intensity));
    }
  }
  if (!hasRobustIntensityVariation(valid_values, finite_xyz)) {
    for (auto & p : cloud) {p.intensity = 0.0f;}
    return false;
  }

  // Lambertian log-compression turns multiplicative range/incidence gain into an additive
  // low-frequency offset while compressing specular metallic glints across LiDAR sensors.
  // Legitimate finite 0.0f returns are preserved; invalid (non-finite) returns remain NaN.
  const double inv = 1.0 / cell_size;
  for (auto & p : cloud) {
    if (!std::isfinite(p.intensity)) {
      p.intensity = std::numeric_limits<float>::quiet_NaN();
    } else if (p.intensity > 0.0f) {
      p.intensity = std::log1p(p.intensity);
    } else {
      p.intensity = 0.0f;
    }
  }

  struct Acc
  {
    double sum{0.0};
    int count{0};
  };
  std::unordered_map<Key3, Acc, Key3Hash> grid;
  grid.reserve(cloud.size() / 4 + 64);
  for (const auto & p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(p.intensity))
    {
      continue;
    }
    const Key3 k{
      static_cast<int64_t>(std::floor(p.x * inv)),
      static_cast<int64_t>(std::floor(p.y * inv)),
      static_cast<int64_t>(std::floor(p.z * inv))};
    auto & a = grid[k];
    a.sum += p.intensity;
    ++a.count;
  }

  // Smooth 3x3x3 neighborhood mean (weights: center=8, face=4, edge=2, corner=1)
  // eliminates abrupt step artifacts across coarse grid cell boundaries.
  std::unordered_map<Key3, double, Key3Hash> smooth_mean;
  smooth_mean.reserve(grid.size());
  for (const auto & kv : grid) {
    double wsum = 0.0;
    double isum = 0.0;
    const auto & k = kv.first;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const auto it = grid.find({k.x + dx, k.y + dy, k.z + dz});
          if (it == grid.end()) {continue;}
          const int manh = std::abs(dx) + std::abs(dy) + std::abs(dz);
          const double w = (manh == 0) ? 8.0 : (manh == 1 ? 4.0 : (manh == 2 ? 2.0 : 1.0));
          isum += w * it->second.sum;
          wsum += w * it->second.count;
        }
      }
    }
    smooth_mean[k] = (wsum > 0.0) ? (isum / wsum) : 0.0;
  }

  for (auto & p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(p.intensity))
    {
      p.intensity = std::numeric_limits<float>::quiet_NaN();
      continue;
    }
    const Key3 k{
      static_cast<int64_t>(std::floor(p.x * inv)),
      static_cast<int64_t>(std::floor(p.y * inv)),
      static_cast<int64_t>(std::floor(p.z * inv))};
    p.intensity = static_cast<float>(p.intensity - smooth_mean[k]);
  }
  return true;
}

struct PlaneMatcher::Index
{
  Index(const Cloud::ConstPtr & target, int threads)
#ifdef _OPENMP
  : tree(target, small_gicp::KdTreeBuilderOMP(threads)) {}
#else
  : tree(target) {(void)threads;}
#endif
  small_gicp::KdTree<Cloud> tree;
};

bool PlaneMatcher::correct(LioFilter & filter, const Cloud & source,
  const Cloud::ConstPtr & target, const Pose & imu_lidar, bool source_has_intensity)
{
  constexpr int k = 8;
  if (!target || target->size() < k || source.empty()) {return false;}
  if (!index_ || index_->tree.points != target) {
    index_ = std::make_shared<Index>(target, config_.threads);
  }
  const auto & tree = index_->tree.kdtree;
  const double radius2 = config_.neighbor_radius * config_.neighbor_radius;
  const double variance = config_.plane_sigma * config_.plane_sigma;
  const double photo_var = config_.intensity_sigma * config_.intensity_sigma;
  const double max_stiff = config_.intensity_max_stiffness_ratio / variance;
  // Work in the IMU frame so a rotation also moves the offset lidar origin.
  std::vector<Vec3> points;
  std::vector<double> intensities;
  std::vector<double> valid_intensities;
  points.reserve(source.size());
  intensities.reserve(source.size());
  valid_intensities.reserve(source.size());
  size_t finite_xyz = 0;
  for (const auto & p : source) {
    points.push_back(imu_lidar * p.getVector3fMap().cast<double>());
    const double inten = static_cast<double>(p.intensity);
    intensities.push_back(inten);
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
      ++finite_xyz;
      if (std::isfinite(inten)) {
        valid_intensities.push_back(inten);
      }
    }
  }
  // Never pair a missing/constant/isolated-outlier intensity scan against textured submap keyframes.
  const bool use_intensity = config_.enable_complementary_intensity &&
    source_has_intensity &&
    hasRobustIntensityVariation(valid_intensities, finite_xyz);
  return filter.update([&](const Pose & pose) {
    // Independent fixed ranges for reproducible reduction across threads.
    std::vector<PlaneSystem> gblocks(config_.threads);
    std::vector<PlaneSystem> pblocks(config_.threads);
#ifdef _OPENMP
#pragma omp parallel for num_threads(config_.threads) schedule(static)
#endif
    for (int block = 0; block < config_.threads; ++block) {
      PlaneSystem gsum;
      PlaneSystem psum;
      const size_t end = points.size() * (block + 1) / config_.threads;
      for (size_t i = points.size() * block / config_.threads; i < end; ++i) {
        const Vec3 q = pose * points[i];
        size_t ids[k];
        double d2[k];
        if (tree.knn_search<k>(q.homogeneous(), ids, d2) != k || d2[k-1] > radius2) {
          continue;
        }
        Vec3 mean = Vec3::Zero();
        Mat3 scatter = Mat3::Zero();
        Vec3 nbs[k];
        double nbi[k];
        double imean = 0.0;
        bool finite_intensity = std::isfinite(intensities[i]);
        for (int j = 0; j < k; ++j) {
          const auto & tp = (*target)[ids[j]];
          nbs[j] = tp.getVector3fMap().cast<double>() - q;
          nbi[j] = static_cast<double>(tp.intensity);
          finite_intensity &= std::isfinite(nbi[j]);
          mean += nbs[j];
          imean += nbi[j];
          scatter.noalias() += nbs[j] * nbs[j].transpose();
        }
        mean /= k;
        imean /= k;
        scatter = scatter / k - mean * mean.transpose();
        Eigen::SelfAdjointEigenSolver<Mat3> eig;
        eig.computeDirect(scatter);
        const auto & ev = eig.eigenvalues();
        // Reject isolated points, lines, edges and thick neighborhoods.
        if (eig.info() != Eigen::Success || ev[1] < config_.plane_min_tangent_variance ||
          ev[0] > config_.plane_max_eigen_ratio * ev[1] ||
          ev[0] > config_.plane_max_normal_variance) {continue;}
        const Vec3 n = eig.eigenvectors().col(0);
        const double r = -n.dot(mean);
        if (std::abs(r) > config_.max_residual) {continue;}
        // A plane fitted on one side of a doorway is a poor extrapolator across
        // the opening. Measure tangent distance in the patch's own principal axes.
        const Vec3 offset = eig.eigenvectors().transpose() * mean;
        const double leverage = offset.y()*offset.y()/ev[1] + offset.z()*offset.z()/ev[2];
        if (leverage > config_.plane_max_leverage) {continue;}
        const double weight = 1.0 /
          (variance + std::max(0.0, ev[0]) * (1.0 + leverage) + r*r);
        gsum.add(points[i], pose, n, q + mean, weight);

        // Projection-free 3D tangent-plane intensity gradient residual reusing the
        // local plane's principal basis (e1, e2) strictly orthogonal to normal n.
        if (use_intensity && finite_intensity) {
          const Vec3 e1 = eig.eigenvectors().col(1);
          const Vec3 e2 = eig.eigenvectors().col(2);
          double var_i = 0.0;
          double cov_u = 0.0;
          double cov_v = 0.0;
          double us[k], vs[k], dis[k];
          for (int j = 0; j < k; ++j) {
            const Vec3 dp = nbs[j] - mean;
            us[j] = e1.dot(dp);
            vs[j] = e2.dot(dp);
            dis[j] = nbi[j] - imean;
            var_i += dis[j] * dis[j];
            cov_u += us[j] * dis[j];
            cov_v += vs[j] * dis[j];
          }
          var_i /= k;
          if (var_i > 0.004) {
            const double g1 = (cov_u / k) / ev[1];
            const double g2 = (cov_v / k) / ev[2];
            double sse = 0.0;
            for (int j = 0; j < k; ++j) {
              const double err = dis[j] - (g1 * us[j] + g2 * vs[j]);
              sse += err * err;
            }
            const double r2 = 1.0 - (sse / k) / var_i;
            const Vec3 grad_w = g1 * e1 + g2 * e2;
            const double gnorm = grad_w.norm();
            if (r2 >= config_.intensity_min_r2 &&
              gnorm >= config_.intensity_min_grad && gnorm <= config_.intensity_max_grad)
            {
              // Map log-intensity at query point q (since q - center = -mean).
              const double pred_i = imean - grad_w.dot(mean);
              const double r_i = pred_i - intensities[i];
              if (std::abs(r_i) <= config_.intensity_max_residual) {
                double w_i = 1.0 / (photo_var + (1.0 - r2) * var_i + r_i * r_i);
                if (w_i * gnorm * gnorm > max_stiff) {
                  w_i = max_stiff / (gnorm * gnorm);
                }
                psum.addPhotometric(points[i], pose, grad_w, r_i, w_i);
              }
            }
          }
        }
      }
      gblocks[block] = gsum;
      pblocks[block] = psum;
    }
    LinearizedStep total;
    for (const auto & block : gblocks) {
      total.geom.information += block.information;
      total.geom.gradient += block.gradient;
      total.geom.squared_error += block.squared_error;
      total.geom.count += block.count;
    }
    for (const auto & block : pblocks) {
      total.photo.information += block.information;
      total.photo.gradient += block.gradient;
      total.photo.squared_error += block.squared_error;
      total.photo.count += block.count;
    }
    return total;
  });
}

}  // namespace my_nav2_frontend
