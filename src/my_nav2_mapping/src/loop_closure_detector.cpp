#include "my_nav2_mapping/loop_closure_detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/pcl/pcl_point.hpp>
#include <small_gicp/pcl/pcl_point_traits.hpp>
#include <small_gicp/pcl/pcl_registration.hpp>

namespace my_nav2_mapping
{
namespace
{

struct VoxelKey
{
  int64_t x, y, z;
  bool operator==(const VoxelKey & o) const {return x == o.x && y == o.y && z == o.z;}
};

struct VoxelKeyHash
{
  size_t operator()(const VoxelKey & k) const
  {
    size_t h = static_cast<size_t>(k.x) * 73856093ULL;
    h ^= static_cast<size_t>(k.y) * 19349663ULL;
    h ^= static_cast<size_t>(k.z) * 83492791ULL;
    return h;
  }
};

double wrapAngle(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a < -M_PI) {a += 2.0 * M_PI;}
  return a;
}

double extractYaw(const Eigen::Matrix3d & R)
{
  return std::atan2(R(1, 0), R(0, 0));
}

double columnCosineDistance(const Eigen::MatrixXd & target, const Eigen::MatrixXd & query, int shift)
{
  const int cols = static_cast<int>(target.cols());
  double sum_cos = 0.0;
  int valid_cols = 0;
  for (int c = 0; c < cols; ++c) {
    const int tc = (c + shift) % cols;
    const auto vq = query.col(c);
    const auto vt = target.col(tc);
    const double nq = vq.norm();
    const double nt = vt.norm();
    if (nq < 1e-6 && nt < 1e-6) {
      continue;
    }
    ++valid_cols;
    if (nq > 1e-6 && nt > 1e-6) {
      sum_cos += std::clamp(vq.dot(vt) / (nq * nt), 0.0, 1.0);
    }
  }
  if (valid_cols == 0) {
    return 1.0;
  }
  return 1.0 - sum_cos / static_cast<double>(valid_cols);
}

// 从 small_gicp 的 6x6 Hessian ([rot(0:3), trans(3:6)]，位于 source/to 局部系右扰动)
// 通过 Schur 补特征分解提取平移与旋转方向的退化缩放矩阵；良态几何时自动退化为单位阵。
bool computeDegeneracyScales(
  const Eigen::Matrix<double, 6, 6> & H_gicp,
  double ratio_thresh,
  Eigen::Matrix3d & trans_scale,
  Eigen::Matrix3d & rot_scale)
{
  trans_scale = Eigen::Matrix3d::Identity();
  rot_scale = Eigen::Matrix3d::Identity();
  if (!H_gicp.allFinite() || !std::isfinite(ratio_thresh) ||
    ratio_thresh < 0.0 || ratio_thresh > 1.0)
  {
    return false;
  }

  const Eigen::Matrix3d Hrr = H_gicp.topLeftCorner<3, 3>() + Eigen::Matrix3d::Identity() * 1e-9;
  const Eigen::Matrix3d Hrt = H_gicp.topRightCorner<3, 3>();
  const Eigen::Matrix3d Htt = H_gicp.bottomRightCorner<3, 3>() + Eigen::Matrix3d::Identity() * 1e-9;

  Eigen::Matrix3d S_t = Htt - Hrt.transpose() * Hrr.ldlt().solve(Hrt);
  S_t = 0.5 * (S_t + S_t.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_t(S_t);
  if (eig_t.info() != Eigen::Success || eig_t.eigenvalues()[2] <= 1e-9) {return false;}

  Eigen::Matrix3d S_r = Hrr - Hrt * Htt.ldlt().solve(Hrt.transpose());
  S_r = 0.5 * (S_r + S_r.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_r(S_r);
  if (eig_r.info() != Eigen::Success || eig_r.eigenvalues()[2] <= 1e-9) {return false;}

  if (ratio_thresh == 0.0) {
    // Degeneracy attenuation disabled: keep isotropic identity weights uniformly across paths.
    return true;
  }

  auto buildScale = [ratio_thresh](
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> & eig, double min_floor)
    {
      Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
      const auto & ev = eig.eigenvalues();
      for (int m = 0; m < 3; ++m) {
        const double r = std::max(0.0, ev[m]) / ev[2];
        double s = 1.0;
        if (r < ratio_thresh) {
          const double u = r / ratio_thresh;
          s = std::max(min_floor, u * u);
        }
        const Eigen::Vector3d v = eig.eigenvectors().col(m);
        M.noalias() += s * (v * v.transpose());
      }
      return M;
    };

  trans_scale = buildScale(eig_t, 1e-4);
  rot_scale = buildScale(eig_r, 1e-3);
  return true;
}

Eigen::Isometry3d projectConstrainedCorrection(
  const Eigen::Isometry3d & odom_rel,
  const Eigen::Isometry3d & gicp_rel,
  const Eigen::Matrix3d & trans_scale,
  const Eigen::Matrix3d & rot_scale)
{
  const Eigen::AngleAxisd dR_aa(odom_rel.linear().transpose() * gicp_rel.linear());
  const Eigen::Vector3d dphi_to = dR_aa.angle() * dR_aa.axis();
  const Eigen::Vector3d dphi_clean = rot_scale * dphi_to;
  const double dphi_norm = dphi_clean.norm();
  const Eigen::Matrix3d R_clean = (dphi_norm > 1e-12) ?
    (odom_rel.linear() * Eigen::AngleAxisd(dphi_norm, dphi_clean / dphi_norm).toRotationMatrix()).eval() :
    odom_rel.linear();

  const Eigen::Vector3d dt_to = R_clean.transpose() * (gicp_rel.translation() - odom_rel.translation());
  const Eigen::Vector3d t_clean = odom_rel.translation() + R_clean * (trans_scale * dt_to);

  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = R_clean;
  out.translation() = t_clean;
  return out;
}

void computeOverlap(
  const small_gicp::KdTree<LoopClosureDetector::Cloud> & target_tree,
  const LoopClosureDetector::Cloud & source,
  const Eigen::Isometry3d & pose,
  double verify_inlier_distance,
  double & inlier_ratio,
  double & fitness_rmse)
{
  const double max_sq = verify_inlier_distance * verify_inlier_distance;
  const Eigen::Matrix3d R = pose.linear();
  const Eigen::Vector3d t = pose.translation();
  size_t inliers = 0;
  double sum_sq = 0.0;
  for (const auto & p : source.points) {
    const Eigen::Vector3d pt = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
    size_t k_idx = 0;
    double k_sq = 0.0;
    if (target_tree.nearest_neighbor_search(
        Eigen::Vector4d(pt.x(), pt.y(), pt.z(), 1.0), &k_idx, &k_sq) > 0 &&
      k_sq <= max_sq)
    {
      ++inliers;
      sum_sq += k_sq;
    }
  }
  inlier_ratio = source.empty() ? 0.0 :
    static_cast<double>(inliers) / static_cast<double>(source.size());
  fitness_rmse = inliers > 0 ?
    std::sqrt(sum_sq / static_cast<double>(inliers)) :
    std::numeric_limits<double>::infinity();
}

}  // namespace

ScanContextDescriptor computeScanContext(
  const pcl::PointCloud<pcl::PointXYZ> & cloud,
  const LoopClosureConfig & config)
{
  ScanContextDescriptor desc;
  desc.num_rings = std::max(1, config.sc_num_rings);
  desc.num_sectors = std::max(1, config.sc_num_sectors);
  desc.matrix = Eigen::MatrixXd::Zero(desc.num_rings, desc.num_sectors);

  const double r_span = std::max(1e-3, config.sc_max_range - config.sc_min_range);
  const double inv_r_span = static_cast<double>(desc.num_rings) / r_span;
  const double inv_two_pi = static_cast<double>(desc.num_sectors) / (2.0 * M_PI);

  for (const auto & pt : cloud.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {continue;}
    const double r_xy = std::hypot(pt.x, pt.y);
    if (r_xy < config.sc_min_range || r_xy >= config.sc_max_range) {continue;}
    const double h = std::clamp(
      static_cast<double>(pt.z) + config.sc_height_offset, 0.0, config.sc_max_height);
    if (h <= 0.0) {continue;}

    const int ri = std::clamp(
      static_cast<int>((r_xy - config.sc_min_range) * inv_r_span), 0, desc.num_rings - 1);
    const double az = std::atan2(pt.y, pt.x) + M_PI;
    const int si = std::clamp(
      static_cast<int>(az * inv_two_pi), 0, desc.num_sectors - 1);
    if (h > desc.matrix(ri, si)) {
      desc.matrix(ri, si) = h;
    }
  }

  desc.ring_key = desc.matrix.rowwise().mean();
  desc.sector_key = desc.matrix.colwise().mean();
  return desc;
}

std::pair<double, double> compareScanContext(
  const ScanContextDescriptor & target,
  const ScanContextDescriptor & query)
{
  const int cols = target.num_sectors;
  if (cols <= 0 || target.num_rings != query.num_rings || target.num_sectors != query.num_sectors) {
    return {1.0, 0.0};
  }

  // 先用一维扇区均值做快速圆周互相关筛选前 6 个候选旋转角，再做完整矩阵列余弦精算
  std::vector<std::pair<double, int>> shift_scores;
  shift_scores.reserve(static_cast<size_t>(cols));
  for (int s = 0; s < cols; ++s) {
    double dot = 0.0;
    for (int c = 0; c < cols; ++c) {
      dot += query.sector_key(c) * target.sector_key((c + s) % cols);
    }
    shift_scores.emplace_back(dot, s);
  }
  const int k_top_shifts = std::min(cols, 6);
  std::partial_sort(
    shift_scores.begin(), shift_scores.begin() + k_top_shifts, shift_scores.end(),
    [](const auto & a, const auto & b) {return a.first > b.first;});

  double best_dist = 1.0;
  int best_shift = 0;
  for (int k = 0; k < k_top_shifts; ++k) {
    const int s = shift_scores[static_cast<size_t>(k)].second;
    const double d = columnCosineDistance(target.matrix, query.matrix, s);
    if (d < best_dist) {
      best_dist = d;
      best_shift = s;
    }
  }
  // 顺便校验最邻近 ±1 扇区，避免粗筛偏移 1 格
  for (int delta : {-1, 1}) {
    const int s = (best_shift + delta + cols) % cols;
    const double d = columnCosineDistance(target.matrix, query.matrix, s);
    if (d < best_dist) {
      best_dist = d;
      best_shift = s;
    }
  }

  const double yaw = wrapAngle(
    static_cast<double>(best_shift) * (2.0 * M_PI / static_cast<double>(cols)));
  return {best_dist, yaw};
}

LoopClosureDetector::LoopClosureDetector(LoopClosureConfig config)
: config_(std::move(config)) {}

LoopClosureDetector::Cloud::Ptr LoopClosureDetector::voxelDownsample(
  const Cloud & input, double leaf)
{
  auto out = std::make_shared<Cloud>();
  if (input.empty()) {return out;}
  if (leaf <= 1e-4) {
    *out = input;
    return out;
  }
  struct Acc {Eigen::Vector3d sum{Eigen::Vector3d::Zero()}; uint32_t count{0};};
  std::unordered_map<VoxelKey, Acc, VoxelKeyHash> grid;
  grid.reserve(input.size() / 4 + 64);
  const double inv = 1.0 / leaf;
  for (const auto & p : input.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {continue;}
    const VoxelKey key{
      static_cast<int64_t>(std::floor(p.x * inv)),
      static_cast<int64_t>(std::floor(p.y * inv)),
      static_cast<int64_t>(std::floor(p.z * inv)),
    };
    auto & cell = grid[key];
    cell.sum += Eigen::Vector3d(p.x, p.y, p.z);
    ++cell.count;
  }
  out->reserve(grid.size());
  for (const auto & kv : grid) {
    const Eigen::Vector3d c = kv.second.sum / static_cast<double>(kv.second.count);
    out->emplace_back(static_cast<float>(c.x()), static_cast<float>(c.y()), static_cast<float>(c.z()));
  }
  return out;
}

void LoopClosureDetector::addKeyframe(const Cloud & cloud)
{
  descriptors_.push_back(computeScanContext(cloud, config_));
  cached_clouds_.push_back(voxelDownsample(cloud, config_.gicp_voxel_leaf));
}

LoopClosureDetector::Cloud::Ptr LoopClosureDetector::buildCandidateSubmap(
  size_t candidate_idx,
  size_t max_allowed_idx,
  const std::vector<Eigen::Isometry3d> & poses) const
{
  const size_t half = static_cast<size_t>(std::max(0, config_.submap_half_window));
  const size_t lo = (candidate_idx > half) ? (candidate_idx - half) : 0;
  const size_t hi = std::min(max_allowed_idx, candidate_idx + half);
  const Eigen::Isometry3d inv_cand = poses[candidate_idx].inverse();

  Cloud merged;
  for (size_t m = lo; m <= hi; ++m) {
    if (m >= cached_clouds_.size() || !cached_clouds_[m]) {continue;}
    const Eigen::Isometry3d rel = inv_cand * poses[m];
    const Eigen::Matrix3f R = rel.linear().cast<float>();
    const Eigen::Vector3f t = rel.translation().cast<float>();
    for (const auto & p : cached_clouds_[m]->points) {
      const Eigen::Vector3f q = R * Eigen::Vector3f(p.x, p.y, p.z) + t;
      merged.emplace_back(q.x(), q.y(), q.z());
    }
  }
  return voxelDownsample(merged, config_.gicp_voxel_leaf);
}

LoopClosureDetector::Cloud::Ptr LoopClosureDetector::buildSpatialSubmap(
  size_t center_idx,
  size_t min_allowed_idx,
  size_t max_allowed_idx,
  const std::vector<Eigen::Isometry3d> & poses,
  double spatial_radius,
  double leaf,
  size_t * num_frames) const
{
  if (num_frames) {*num_frames = 0;}
  if (center_idx < min_allowed_idx || center_idx > max_allowed_idx ||
    center_idx >= poses.size() || center_idx >= cached_clouds_.size())
  {
    return std::make_shared<Cloud>();
  }
  const Eigen::Isometry3d inv_center = poses[center_idx].inverse();
  const Eigen::Vector3d cpos = poses[center_idx].translation();
  const double r2 = spatial_radius * spatial_radius;

  std::vector<size_t> selected;
  selected.push_back(center_idx);
  for (size_t i = center_idx; i > min_allowed_idx; --i) {
    const size_t m = i - 1;
    if ((poses[m].translation() - cpos).squaredNorm() > r2) {break;}
    selected.push_back(m);
  }
  for (size_t m = center_idx + 1; m <= max_allowed_idx && m < poses.size(); ++m) {
    if ((poses[m].translation() - cpos).squaredNorm() > r2) {break;}
    selected.push_back(m);
  }
  constexpr size_t kMaxSubmapFrames = 25;
  if (selected.size() > kMaxSubmapFrames) {
    std::sort(selected.begin(), selected.end());
    std::vector<size_t> slim;
    slim.reserve(kMaxSubmapFrames);
    for (size_t k = 0; k < kMaxSubmapFrames; ++k) {
      slim.push_back(selected[k * (selected.size() - 1) / (kMaxSubmapFrames - 1)]);
    }
    selected = std::move(slim);
  }

  if (num_frames) {*num_frames = selected.size();}
  Cloud merged;
  for (size_t m : selected) {
    if (m >= cached_clouds_.size() || !cached_clouds_[m]) {continue;}
    const Eigen::Isometry3d rel = inv_center * poses[m];
    const Eigen::Matrix3f R = rel.linear().cast<float>();
    const Eigen::Vector3f t = rel.translation().cast<float>();
    for (const auto & p : cached_clouds_[m]->points) {
      const Eigen::Vector3f q = R * Eigen::Vector3f(p.x, p.y, p.z) + t;
      if (q.squaredNorm() <= r2) {
        merged.emplace_back(q.x(), q.y(), q.z());
      }
    }
  }
  return voxelDownsample(merged, leaf);
}

bool LoopClosureDetector::verifyWithGicp(
  const Cloud::Ptr & target_submap,
  const Cloud::Ptr & query_cloud,
  const Eigen::Isometry3d & init_guess,
  Eigen::Isometry3d & refined_pose,
  double & inlier_ratio,
  double & fitness_rmse,
  Eigen::Matrix<double, 6, 6> * final_hessian,
  bool allow_degenerate_submap) const
{
  const size_t min_pts = allow_degenerate_submap ? 160u : 80u;
  if (!target_submap || !query_cloud || target_submap->size() < min_pts ||
    query_cloud->size() < min_pts)
  {
    return false;
  }
  small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> reg;
  reg.setRegistrationType("GICP");
  reg.setNumThreads(config_.gicp_num_threads);
  reg.setNumNeighborsForCovariance(20);
  reg.setMaxCorrespondenceDistance(config_.gicp_max_correspondence_distance);
  const int max_iters = allow_degenerate_submap ?
    std::min(config_.gicp_max_iterations, 25) : config_.gicp_max_iterations;
  constexpr double kSubmapTransEps = 5e-3;
  constexpr double kSubmapRotEps = 2e-3;
  reg.setMaximumIterations(max_iters);
  if (allow_degenerate_submap) {
    reg.setTransformationEpsilon(kSubmapTransEps);
    reg.setRotationEpsilon(kSubmapRotEps);
  }
  reg.setInputTarget(target_submap);
  reg.setInputSource(query_cloud);

  Cloud aligned;
  reg.align(aligned, init_guess.matrix().cast<float>());
  if (!allow_degenerate_submap && !reg.hasConverged()) {return false;}

  auto res = reg.getRegistrationResult();
  const size_t min_inliers = allow_degenerate_submap ? 120u : 50u;
  if (res.num_inliers < min_inliers || !res.T_target_source.matrix().allFinite() ||
    !res.H.allFinite())
  {
    return false;
  }

  if (allow_degenerate_submap && !reg.hasConverged()) {
    // Raw 6-DOF GICP hit the iteration limit (typically due to axial sliding along a
    // degenerate corridor/tunnel). Run a 1-iteration probe reusing cached KD-trees and
    // covariances to verify that all observable components have genuinely converged.
    Eigen::Matrix3d prev_t_scale = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d prev_r_scale = Eigen::Matrix3d::Identity();
    if (!computeDegeneracyScales(
        res.H, config_.degeneracy_ratio_thresh, prev_t_scale, prev_r_scale))
    {
      return false;
    }
    const Eigen::Isometry3d prev_T = res.T_target_source;
    reg.setMaximumIterations(1);
    Cloud probe_aligned;
    reg.align(probe_aligned, prev_T.matrix().cast<float>());
    const auto & next_res = reg.getRegistrationResult();
    if (next_res.num_inliers < min_inliers ||
      !next_res.T_target_source.matrix().allFinite() ||
      !next_res.H.allFinite() || !next_res.b.allFinite())
    {
      return false;
    }
    if (!reg.hasConverged()) {
      Eigen::Matrix3d next_t_scale = Eigen::Matrix3d::Identity();
      Eigen::Matrix3d next_r_scale = Eigen::Matrix3d::Identity();
      if (!computeDegeneracyScales(
          next_res.H, config_.degeneracy_ratio_thresh, next_t_scale, next_r_scale))
      {
        return false;
      }
      const Eigen::Isometry3d dT = prev_T.inverse() * next_res.T_target_source;
      const Eigen::AngleAxisd dR_aa(dT.linear());
      const Eigen::Vector3d dphi_to = dR_aa.angle() * dR_aa.axis();
      const double obs_dt = (next_t_scale * dT.translation()).norm();
      const double obs_dr = (next_r_scale * dphi_to).norm();

      const Eigen::Isometry3d proj_prev =
        projectConstrainedCorrection(init_guess, prev_T, prev_t_scale, prev_r_scale);
      const Eigen::Isometry3d proj_next =
        projectConstrainedCorrection(init_guess, next_res.T_target_source, next_t_scale, next_r_scale);
      const Eigen::Isometry3d proj_diff = proj_prev.inverse() * proj_next;
      const double proj_dt = proj_diff.translation().norm();
      const double proj_dr = Eigen::AngleAxisd(proj_diff.linear()).angle();

      const bool step_zero = dT.translation().norm() < 1e-9 && dR_aa.angle() < 1e-9;
      double gn_obs_dt = 0.0;
      double gn_obs_dr = 0.0;
      if (step_zero) {
        const Eigen::Matrix<double, 6, 6> H_damped =
          next_res.H + 1e-3 * Eigen::Matrix<double, 6, 6>::Identity();
        const Eigen::Matrix<double, 6, 1> gn_step = H_damped.ldlt().solve(-next_res.b);
        if (!gn_step.allFinite()) {return false;}
        gn_obs_dr = (next_r_scale * gn_step.head<3>()).norm();
        gn_obs_dt = (next_t_scale * gn_step.tail<3>()).norm();
      }
      if (obs_dt > kSubmapTransEps || obs_dr > kSubmapRotEps ||
        proj_dt > kSubmapTransEps || proj_dr > kSubmapRotEps ||
        (step_zero && (gn_obs_dt > kSubmapTransEps || gn_obs_dr > kSubmapRotEps)))
      {
        return false;
      }
    }
    res = next_res;
  }

  // 正交化位姿并做合理倾角门控（相对初值倾角，兼容任意斜坡/倾斜坐标系）
  Eigen::Quaterniond q(res.T_target_source.linear());
  if (!q.coeffs().allFinite() || q.norm() < 1e-6) {return false;}
  q.normalize();
  const Eigen::Matrix3d R = q.toRotationMatrix();
  const Eigen::Matrix3d R_rel_tilt = allow_degenerate_submap ?
    (init_guess.linear().transpose() * R).eval() : R;
  const double tilt = std::acos(std::clamp(R_rel_tilt(2, 2), -1.0, 1.0));
  if (tilt > config_.max_tilt_rad) {return false;}

  // 使用 small_gicp KD 树计算严格的欧氏内点重叠率与欧氏 RMSE
  small_gicp::KdTree<Cloud> target_tree(
    target_submap, small_gicp::KdTreeBuilderOMP(config_.gicp_num_threads));
  const double max_sq = config_.verify_inlier_distance * config_.verify_inlier_distance;
  const Eigen::Vector3d t = res.T_target_source.translation();

  size_t inliers = 0;
  double sum_sq = 0.0;
  for (const auto & p : query_cloud->points) {
    const Eigen::Vector3d pt = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
    size_t k_idx = 0;
    double k_sq_dist = 0.0;
    if (target_tree.nearest_neighbor_search(
        Eigen::Vector4d(pt.x(), pt.y(), pt.z(), 1.0), &k_idx, &k_sq_dist) > 0 &&
      k_sq_dist <= max_sq)
    {
      ++inliers;
      sum_sq += k_sq_dist;
    }
  }
  if (inliers == 0) {return false;}

  inlier_ratio = static_cast<double>(inliers) / static_cast<double>(query_cloud->size());
  fitness_rmse = std::sqrt(sum_sq / static_cast<double>(inliers));
  if (inlier_ratio < config_.min_inlier_ratio || fitness_rmse > config_.max_fitness_rmse) {
    return false;
  }

  refined_pose = Eigen::Isometry3d::Identity();
  refined_pose.linear() = R;
  refined_pose.translation() = t;
  if (final_hessian) {*final_hessian = res.H;}
  return true;
}

std::optional<LoopMatch> LoopClosureDetector::detect(
  size_t cur_idx,
  const std::vector<Eigen::Isometry3d> & poses,
  const std::vector<double> & cumulative_distances)
{
  if (cur_idx >= descriptors_.size() || cur_idx >= poses.size() ||
    cur_idx >= cumulative_distances.size() || cur_idx < config_.min_keyframe_gap)
  {
    return std::nullopt;
  }
  if (has_detected_loop_ && cur_idx < last_loop_idx_ + config_.cooldown_keyframes) {
    return std::nullopt;
  }

  const size_t max_cand = cur_idx - config_.min_keyframe_gap;
  const Eigen::Vector2d cur_xy = poses[cur_idx].translation().head<2>();
  const double cur_dist = cumulative_distances[cur_idx];
  const auto & cur_sc = descriptors_[cur_idx];

  struct Candidate
  {
    size_t idx{0};
    double sc_dist{1.0};
    double sc_yaw{0.0};
    double xy_dist{0.0};
    bool within_radius{false};
  };
  std::vector<Candidate> candidates;

  // 路径 1：按 2D XY 距离召回（不受垂向 Z 累计漂移影响，如 KITTI 07 的 -2.9 m Z 漂移）
  std::vector<std::pair<double, size_t>> ring_ranked;
  ring_ranked.reserve(max_cand + 1);
  size_t nearest_spatial_idx = poses.size();
  double nearest_spatial_dxy = config_.search_radius_xy;
  for (size_t j = 0; j <= max_cand; ++j) {
    const double travel = cur_dist - cumulative_distances[j];
    if (travel < config_.min_travel_distance) {continue;}
    const double d_xy = (poses[j].translation().head<2>() - cur_xy).norm();
    const double max_allowed_xy = std::max(config_.search_radius_xy, config_.max_drift_ratio_xy * travel);
    if (d_xy <= config_.search_radius_xy) {
      if (d_xy < nearest_spatial_dxy) {
        nearest_spatial_dxy = d_xy;
        nearest_spatial_idx = j;
      }
      const auto [sc_d, sc_yaw] = compareScanContext(descriptors_[j], cur_sc);
      if (sc_d <= config_.sc_max_distance) {
        candidates.push_back(Candidate{j, sc_d, sc_yaw, d_xy, true});
      }
    } else if (config_.enable_sc_global_recall && d_xy <= max_allowed_xy) {
      const double rk_d = (descriptors_[j].ring_key - cur_sc.ring_key).squaredNorm();
      ring_ranked.emplace_back(rk_d, j);
    }
  }

  // 路径 2：全局 Scan Context 召回（用于超大漂移或反向重访场景）
  if (config_.enable_sc_global_recall && !ring_ranked.empty()) {
    const size_t k_top = std::min(ring_ranked.size(), static_cast<size_t>(std::max(1, config_.sc_top_k)));
    std::partial_sort(
      ring_ranked.begin(), ring_ranked.begin() + static_cast<ptrdiff_t>(k_top), ring_ranked.end(),
      [](const auto & a, const auto & b) {return a.first < b.first;});
    for (size_t k = 0; k < k_top; ++k) {
      const size_t j = ring_ranked[k].second;
      const auto [sc_d, sc_yaw] = compareScanContext(descriptors_[j], cur_sc);
      if (sc_d <= config_.sc_global_max_distance) {
        const double d_xy = (poses[j].translation().head<2>() - cur_xy).norm();
        candidates.push_back(Candidate{j, sc_d, sc_yaw, d_xy, false});
      }
    }
  }

  std::optional<LoopMatch> best_match;
  if (!candidates.empty()) {
    // 优先验证空间近邻中 SC 相似度最高的候选，其次全局高置信 SC 候选
    std::sort(candidates.begin(), candidates.end(), [](const Candidate & a, const Candidate & b) {
        if (a.within_radius != b.within_radius) {return a.within_radius > b.within_radius;}
        return a.sc_dist < b.sc_dist;
      });

    // 最多验证 2 个相互间隔 >= 10 帧的不同候选
    std::vector<Candidate> shortlist;
    for (const auto & c : candidates) {
      bool too_close = false;
      for (const auto & s : shortlist) {
        if (std::abs(static_cast<ptrdiff_t>(c.idx) - static_cast<ptrdiff_t>(s.idx)) < 10) {
          too_close = true;
          break;
        }
      }
      if (!too_close) {
        shortlist.push_back(c);
        if (shortlist.size() >= 2) {break;}
      }
    }

    const auto & query_cloud = cached_clouds_[cur_idx];
    for (const auto & cand : shortlist) {
      const auto target_submap = buildCandidateSubmap(cand.idx, max_cand, poses);
      std::vector<Eigen::Isometry3d> guesses;
      double odom_yaw = 0.0;
      if (cand.within_radius) {
        Eigen::Isometry3d odom_rel = poses[cand.idx].inverse() * poses[cur_idx];
        // 将初值 Z 清零，避免大垂向累计漂移把初值拉出对应点搜索半径
        odom_rel.translation().z() = 0.0;
        odom_yaw = extractYaw(odom_rel.linear());
        guesses.push_back(odom_rel);

        const double sc_yaw_diff = std::abs(wrapAngle(cand.sc_yaw - odom_yaw));
        if (sc_yaw_diff > 0.45 &&
          (config_.max_yaw_diff_rad <= 0.0 || sc_yaw_diff <= config_.max_yaw_diff_rad))
        {
          Eigen::Isometry3d sc_guess = Eigen::Isometry3d::Identity();
          sc_guess.linear() = Eigen::AngleAxisd(cand.sc_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
          guesses.push_back(sc_guess);
        }
      } else {
        Eigen::Isometry3d sc_guess = Eigen::Isometry3d::Identity();
        sc_guess.linear() = Eigen::AngleAxisd(cand.sc_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        guesses.push_back(sc_guess);
      }

      for (const auto & guess : guesses) {
        Eigen::Isometry3d refined = Eigen::Isometry3d::Identity();
        double inlier_ratio = 0.0;
        double fitness_rmse = 0.0;
        Eigen::Matrix<double, 6, 6> hessian = Eigen::Matrix<double, 6, 6>::Zero();
        if (verifyWithGicp(
            target_submap, query_cloud, guess, refined, inlier_ratio, fitness_rmse, &hessian))
        {
          const double max_trans = cand.within_radius ? (config_.search_radius_xy + 8.0) : 12.0;
          if (refined.translation().head<2>().norm() > max_trans ||
            std::abs(refined.translation().z()) > 8.0)
          {
            continue;
          }
          if (cand.within_radius && config_.max_yaw_diff_rad > 0.0) {
            const double refined_yaw = extractYaw(refined.linear());
            if (std::abs(wrapAngle(refined_yaw - odom_yaw)) > config_.max_yaw_diff_rad) {
              continue;
            }
          }
          Eigen::Matrix3d trans_scale = Eigen::Matrix3d::Identity();
          Eigen::Matrix3d rot_scale = Eigen::Matrix3d::Identity();
          computeDegeneracyScales(hessian, config_.degeneracy_ratio_thresh, trans_scale, rot_scale);
          Eigen::Isometry3d final_pose = refined;
          if (cand.within_radius &&
            ((trans_scale - Eigen::Matrix3d::Identity()).norm() > 1e-3 ||
            (rot_scale - Eigen::Matrix3d::Identity()).norm() > 1e-3))
          {
            const Eigen::Isometry3d odom_rel = poses[cand.idx].inverse() * poses[cur_idx];
            final_pose = projectConstrainedCorrection(odom_rel, refined, trans_scale, rot_scale);
            small_gicp::KdTree<Cloud> target_tree(
              target_submap, small_gicp::KdTreeBuilderOMP(config_.gicp_num_threads));
            computeOverlap(
              target_tree, *query_cloud, final_pose, config_.verify_inlier_distance,
              inlier_ratio, fitness_rmse);
            if (inlier_ratio < config_.min_inlier_ratio ||
              fitness_rmse > config_.max_fitness_rmse)
            {
              continue;
            }
          }
          if (!best_match || fitness_rmse < best_match->fitness_rmse) {
            best_match = LoopMatch{
              cand.idx, cur_idx, final_pose, cand.sc_dist, inlier_ratio, fitness_rmse,
              trans_scale, rot_scale};
          }
          break;
        }
      }
    }
  }

  // 路径 3：反向/大视角重访的双侧空间子图回环（解决前向窄视场雷达背对背无重合 + 退化方向自适应约束）
  if (!best_match && config_.enable_submap_revisit && nearest_spatial_idx < poses.size() &&
    (!has_submap_attempt_ || cur_idx >= last_submap_attempt_idx_ + std::max<size_t>(1, config_.submap_attempt_stride)))
  {
    const Eigen::Isometry3d odom_rel = poses[nearest_spatial_idx].inverse() * poses[cur_idx];
    const double odom_yaw = extractYaw(odom_rel.linear());
    if (std::abs(odom_yaw) >= config_.submap_revisit_min_yaw_rad) {
      has_submap_attempt_ = true;
      last_submap_attempt_idx_ = cur_idx;
      const size_t mid = (nearest_spatial_idx + cur_idx) / 2;
      if (mid > nearest_spatial_idx + 5 && cur_idx > mid + 5) {
        const size_t target_max = std::min(max_cand, mid - 5);
        const size_t query_min = mid + 5;
        const double radius = std::min(config_.submap_spatial_radius, 0.5 * config_.min_travel_distance);
        const double submap_leaf = std::max(0.35, config_.gicp_voxel_leaf);
        size_t target_frames = 0;
        size_t query_frames = 0;
        const auto target_submap = buildSpatialSubmap(
          nearest_spatial_idx, 0, target_max, poses, radius, submap_leaf, &target_frames);
        const auto query_submap = buildSpatialSubmap(
          cur_idx, query_min, cur_idx, poses, radius, submap_leaf, &query_frames);
        if (target_frames < 3u || query_frames < 3u ||
          target_submap->size() < 160u || query_submap->size() < 160u)
        {
          return best_match;
        }
        // Require genuine initial spatial overlap at odom_rel before GICP so
        // non-overlapping back-to-back scans cannot slide into artificial overlap.
        small_gicp::KdTree<Cloud> target_tree(
          target_submap, small_gicp::KdTreeBuilderOMP(config_.gicp_num_threads));
        double init_inlier_ratio = 0.0;
        double init_rmse = 0.0;
        computeOverlap(
          target_tree, *query_submap, odom_rel,
          std::min(config_.gicp_max_correspondence_distance, 1.8),
          init_inlier_ratio, init_rmse);
        if (init_inlier_ratio < 0.50) {
          return best_match;
        }

        Eigen::Isometry3d refined = Eigen::Isometry3d::Identity();
        double inlier_ratio = 0.0;
        double fitness_rmse = 0.0;
        Eigen::Matrix<double, 6, 6> hessian = Eigen::Matrix<double, 6, 6>::Zero();
        if (verifyWithGicp(
            target_submap, query_submap, odom_rel, refined, inlier_ratio, fitness_rmse,
            &hessian, true))
        {
          const double refined_yaw = extractYaw(refined.linear());
          const bool yaw_ok = config_.max_yaw_diff_rad <= 0.0 ||
            std::abs(wrapAngle(refined_yaw - odom_yaw)) <= config_.max_yaw_diff_rad;
          if (yaw_ok) {
            Eigen::Matrix3d trans_scale = Eigen::Matrix3d::Identity();
            Eigen::Matrix3d rot_scale = Eigen::Matrix3d::Identity();
            if (computeDegeneracyScales(hessian, config_.degeneracy_ratio_thresh, trans_scale, rot_scale)) {
              const Eigen::Isometry3d constrained =
                projectConstrainedCorrection(odom_rel, refined, trans_scale, rot_scale);
              // Re-verify overlap AT the degeneracy-constrained pose so non-overlapping
              // scans cannot pass by sliding along a degenerate tunnel axis!
              double cinlier_ratio = 0.0;
              double crmse = std::numeric_limits<double>::infinity();
              computeOverlap(
                target_tree, *query_submap, constrained, config_.verify_inlier_distance,
                cinlier_ratio, crmse);
              const double max_trans = config_.search_radius_xy + 8.0;
              if (cinlier_ratio >= config_.min_inlier_ratio &&
                crmse <= config_.max_fitness_rmse &&
                constrained.translation().head<2>().norm() <= max_trans &&
                std::abs(constrained.translation().z()) <= 8.0)
              {
                const auto [sc_d, _] = compareScanContext(descriptors_[nearest_spatial_idx], cur_sc);
                best_match = LoopMatch{
                  nearest_spatial_idx, cur_idx, constrained, sc_d, cinlier_ratio, crmse,
                  trans_scale, rot_scale};
              }
            }
          }
        }
      }
    }
  }

  if (best_match) {
    last_loop_idx_ = cur_idx;
    has_detected_loop_ = true;
  }
  return best_match;
}

}  // namespace my_nav2_mapping
