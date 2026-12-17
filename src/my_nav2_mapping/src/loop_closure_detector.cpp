#include "my_nav2_mapping/loop_closure_detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <unordered_map>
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

bool LoopClosureDetector::verifyWithGicp(
  const Cloud::Ptr & target_submap,
  const Cloud::Ptr & query_cloud,
  const Eigen::Isometry3d & init_guess,
  Eigen::Isometry3d & refined_pose,
  double & inlier_ratio,
  double & fitness_rmse) const
{
  if (!target_submap || !query_cloud || target_submap->size() < 80 || query_cloud->size() < 80) {
    return false;
  }
  small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> reg;
  reg.setRegistrationType("GICP");
  reg.setNumThreads(config_.gicp_num_threads);
  reg.setNumNeighborsForCovariance(20);
  reg.setMaxCorrespondenceDistance(config_.gicp_max_correspondence_distance);
  reg.setMaximumIterations(config_.gicp_max_iterations);
  reg.setInputTarget(target_submap);
  reg.setInputSource(query_cloud);

  Cloud aligned;
  reg.align(aligned, init_guess.matrix().cast<float>());
  if (!reg.hasConverged()) {return false;}

  const auto & res = reg.getRegistrationResult();
  if (res.num_inliers < 50 || !res.T_target_source.matrix().allFinite()) {return false;}

  // 正交化位姿并做合理倾角门控
  Eigen::Quaterniond q(res.T_target_source.linear());
  if (!q.coeffs().allFinite() || q.norm() < 1e-6) {return false;}
  q.normalize();
  const Eigen::Matrix3d R = q.toRotationMatrix();
  const double tilt = std::acos(std::clamp(R(2, 2), -1.0, 1.0));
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
  for (size_t j = 0; j <= max_cand; ++j) {
    const double travel = cur_dist - cumulative_distances[j];
    if (travel < config_.min_travel_distance) {continue;}
    const double d_xy = (poses[j].translation().head<2>() - cur_xy).norm();
    const double max_allowed_xy = std::max(config_.search_radius_xy, config_.max_drift_ratio_xy * travel);
    if (d_xy <= config_.search_radius_xy) {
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

  if (candidates.empty()) {return std::nullopt;}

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
  std::optional<LoopMatch> best_match;
  for (const auto & cand : shortlist) {
    const auto target_submap = buildCandidateSubmap(cand.idx, max_cand, poses);
    std::vector<Eigen::Isometry3d> guesses;
    if (cand.within_radius) {
      Eigen::Isometry3d odom_rel = poses[cand.idx].inverse() * poses[cur_idx];
      // 将初值 Z 清零，避免大垂向累计漂移把初值拉出对应点搜索半径
      odom_rel.translation().z() = 0.0;
      guesses.push_back(odom_rel);

      const double odom_yaw = extractYaw(odom_rel.linear());
      if (std::abs(wrapAngle(cand.sc_yaw - odom_yaw)) > 0.45) {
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
      if (verifyWithGicp(target_submap, query_cloud, guess, refined, inlier_ratio, fitness_rmse)) {
        const double max_trans = cand.within_radius ? (config_.search_radius_xy + 8.0) : 12.0;
        if (refined.translation().head<2>().norm() > max_trans ||
          std::abs(refined.translation().z()) > 8.0)
        {
          continue;
        }
        if (!best_match || fitness_rmse < best_match->fitness_rmse) {
          best_match = LoopMatch{cand.idx, cur_idx, refined, cand.sc_dist, inlier_ratio, fitness_rmse};
        }
        break;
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
