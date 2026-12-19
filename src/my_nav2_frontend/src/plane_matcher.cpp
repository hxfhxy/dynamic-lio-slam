#include "my_nav2_frontend/plane_matcher.hpp"

#include <array>
#include <cmath>
#include <Eigen/Eigenvalues>
#include <small_gicp/pcl/pcl_point_traits.hpp>
#include <small_gicp/ann/kdtree.hpp>
#ifdef _OPENMP
#include <small_gicp/ann/kdtree_omp.hpp>
#endif

namespace my_nav2_frontend
{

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
  const Cloud::ConstPtr & target, const Pose & imu_lidar)
{
  constexpr int k = 8;
  if (!target || target->size() < k || source.empty()) {return false;}
  if (!index_ || index_->tree.points != target) {
    index_ = std::make_shared<Index>(target, config_.threads);
  }
  const auto & tree = index_->tree.kdtree;
  const double radius2 = config_.neighbor_radius * config_.neighbor_radius;
  const double variance = config_.plane_sigma * config_.plane_sigma;
  // Work in the IMU frame so a rotation also moves the offset lidar origin.
  std::vector<Vec3> points;
  points.reserve(source.size());
  for (const auto & p : source) {
    points.push_back(imu_lidar * p.getVector3fMap().cast<double>());
  }
  return filter.update([&](const Pose & pose) {
    // Independent fixed ranges for reproducible reduction across threads.
    std::vector<PlaneSystem> blocks(config_.threads);
#ifdef _OPENMP
#pragma omp parallel for num_threads(config_.threads) schedule(static)
#endif
    for (int block = 0; block < config_.threads; ++block) {
      PlaneSystem sum;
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
        for (auto id : ids) {
          const Vec3 dp = (*target)[id].getVector3fMap().cast<double>() - q;
          mean += dp;
          scatter.noalias() += dp * dp.transpose();
        }
        mean /= k;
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
        sum.add(points[i], pose, n, q + mean, weight);
      }
      blocks[block] = sum;
    }
    PlaneSystem total;
    for (const auto & block : blocks) {
      total.information += block.information;
      total.gradient += block.gradient;
      total.squared_error += block.squared_error;
      total.count += block.count;
    }
    return total;
  });
}

}  // namespace my_nav2_frontend
