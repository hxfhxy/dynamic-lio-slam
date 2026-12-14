#include "my_nav2_costmap/temporal_voxel_grid.hpp"

#include <algorithm>
#include <cmath>

namespace my_nav2_costmap
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
}  // namespace

TemporalVoxelGrid::TemporalVoxelGrid(const Config & config)
: config_(config)
{
  config_.xy_resolution = std::max(0.01, config_.xy_resolution);
  config_.z_resolution = std::max(0.02, config_.z_resolution);
  config_.num_az_bins = std::max(16, config_.num_az_bins);
  config_.num_el_bins = std::max(2, config_.num_el_bins);
  config_.az_neighbor_radius = std::max(0, config_.az_neighbor_radius);
  config_.free_clear_hits = std::max(1, config_.free_clear_hits);
  range_image_.assign(
    static_cast<size_t>(config_.num_az_bins) * static_cast<size_t>(config_.num_el_bins),
    std::numeric_limits<float>::infinity());
}

int TemporalVoxelGrid::azBin(double az) const
{
  double norm = (az + kPi) / kTwoPi;
  norm -= std::floor(norm);
  int bin = static_cast<int>(norm * static_cast<double>(config_.num_az_bins));
  if (bin >= config_.num_az_bins) {
    bin = config_.num_az_bins - 1;
  }
  return std::max(0, bin);
}

void TemporalVoxelGrid::eraseVoxel(const VoxelKey & key, DirtyBounds & bounds)
{
  const double wx = (static_cast<double>(key.x) + 0.5) * config_.xy_resolution;
  const double wy = (static_cast<double>(key.y) + 0.5) * config_.xy_resolution;
  bounds.touch(wx, wy, config_.xy_resolution);

  const ColumnKey col{key.x, key.y};
  auto col_it = columns_.find(col);
  if (col_it != columns_.end()) {
    if (--col_it->second <= 0) {
      columns_.erase(col_it);
    }
  }
}

DirtyBounds TemporalVoxelGrid::integrateScan(
  double stamp_s,
  const Eigen::Isometry3d & world_from_sensor,
  const std::vector<Eigen::Vector3d> & sensor_points,
  const Eigen::Isometry3d * base_from_sensor)
{
  DirtyBounds bounds;
  const int n_az = config_.num_az_bins;
  const int n_el = config_.num_el_bins;
  const double el_span = std::max(1e-6, config_.max_elevation_rad - config_.min_elevation_rad);
  const double el_scale = static_cast<double>(n_el - 1) / el_span;
  const double inv_xy = 1.0 / config_.xy_resolution;
  const double inv_z = 1.0 / config_.z_resolution;

  std::fill(range_image_.begin(), range_image_.end(), std::numeric_limits<float>::infinity());

  // 1. 构建当前帧球面深度图（保留全部有限点含地面与高墙），并标记障碍高度段内的 3D 体素
  for (const auto & pt : sensor_points) {
    if (!pt.allFinite()) {
      continue;
    }
    if (config_.filter_self_box && base_from_sensor != nullptr) {
      const Eigen::Vector3d bp = (*base_from_sensor) * pt;
      if ((bp.array() >= config_.self_min.array()).all() &&
        (bp.array() <= config_.self_max.array()).all())
      {
        continue;
      }
    }
    const double r = pt.norm();
    if (r < config_.obstacle_min_range) {
      continue;
    }

    const double horiz = std::hypot(pt.x(), pt.y());
    const double el = std::atan2(pt.z(), horiz);
    const double el_f = (el - config_.min_elevation_rad) * el_scale;
    if (el_f >= -0.5 && el_f <= static_cast<double>(n_el) - 0.5) {
      const int el_bin = std::clamp(static_cast<int>(std::lround(el_f)), 0, n_el - 1);
      const int az_bin = azBin(std::atan2(pt.y(), pt.x()));
      float & slot = range_image_[static_cast<size_t>(el_bin) * static_cast<size_t>(n_az) +
          static_cast<size_t>(az_bin)];
      const float rf = static_cast<float>(r);
      if (rf < slot) {
        slot = rf;
      }
    }

    if (r > config_.obstacle_max_range) {
      continue;
    }
    const Eigen::Vector3d wp = world_from_sensor * pt;
    if (wp.z() < config_.min_obstacle_height || wp.z() > config_.max_obstacle_height) {
      continue;
    }
    const VoxelKey key{
      static_cast<int32_t>(std::floor(wp.x() * inv_xy)),
      static_cast<int32_t>(std::floor(wp.y() * inv_xy)),
      static_cast<int32_t>(std::floor(wp.z() * inv_z))
    };
    auto it = voxels_.find(key);
    if (it == voxels_.end()) {
      voxels_.emplace(key, VoxelState{wp, stamp_s, 0, 1});
      ++columns_[ColumnKey{key.x, key.y}];
      bounds.touch(wp.x(), wp.y(), config_.xy_resolution);
    } else {
      it->second.point = wp;
      it->second.last_seen_s = stamp_s;
      it->second.clear_streak = 0;
      if (it->second.hit_count < 1000) {
        ++it->second.hit_count;
      }
    }
  }

  // 2. 基于当前帧球面深度图做可见性感知时空清空：
  //    - 穿透（含天空 inf 射线）-> 累计 clear_streak，满足 free_clear_hits 且超过 free_decay_time 即刻清除
  //    - 被更近物体遮挡或超出垂直视场 -> 保护静态桌椅（仅当 occluded_decay_time > 0 时才超时淘汰）
  //    - 同深度命中 -> 刷新 last_seen_s，防止静态桌沿/细柱抖动
  const Eigen::Isometry3d sensor_from_world = world_from_sensor.inverse();
  for (auto it = voxels_.begin(); it != voxels_.end(); ) {
    if (it->second.last_seen_s == stamp_s) {
      ++it;
      continue;
    }

    const VoxelKey key = it->first;
    // 用真实命中三维点做仰角/方位角投影，避免体素中心高度四舍五入把 +15° 顶环误推到视场外
    const Eigen::Vector3d ps = sensor_from_world * it->second.point;
    const double r_vox = ps.norm();
    const double age = stamp_s - it->second.last_seen_s;

    if (r_vox < config_.obstacle_min_range || r_vox > config_.clear_max_range) {
      if (config_.occluded_decay_time > 0.0 && age >= config_.occluded_decay_time) {
        eraseVoxel(key, bounds);
        it = voxels_.erase(it);
      } else {
        ++it;
      }
      continue;
    }

    const double horiz = std::hypot(ps.x(), ps.y());
    const double el = std::atan2(ps.z(), horiz);
    const double el_f = (el - config_.min_elevation_rad) * el_scale;
    // 仅短暂出现（<6帧）且落出视场/被遮挡的体素按瞬态动障自动超时清理；多次稳定命中的静态桌椅长久保留
    const double effective_occluded_decay = (config_.occluded_decay_time > 0.0)
      ? config_.occluded_decay_time
      : ((it->second.hit_count < 6) ? 1.5 : 0.0);
    if (el_f < -0.5 || el_f > static_cast<double>(n_el) - 0.5) {
      // 超出雷达垂直视场（例如近距高桌面升至 +15° 以上）：视为不可见/遮挡而非自由空间
      if (effective_occluded_decay > 0.0 && age >= effective_occluded_decay) {
        eraseVoxel(key, bounds);
        it = voxels_.erase(it);
      } else {
        ++it;
      }
      continue;
    }

    const int el_bin = std::clamp(static_cast<int>(std::lround(el_f)), 0, n_el - 1);
    const int az_center = azBin(std::atan2(ps.y(), ps.x()));
    double r_min = std::numeric_limits<double>::infinity();
    const size_t row_offset = static_cast<size_t>(el_bin) * static_cast<size_t>(n_az);
    for (int da = -config_.az_neighbor_radius; da <= config_.az_neighbor_radius; ++da) {
      int az_idx = (az_center + da) % n_az;
      if (az_idx < 0) {
        az_idx += n_az;
      }
      const double candidate = static_cast<double>(range_image_[row_offset + static_cast<size_t>(az_idx)]);
      if (candidate < r_min) {
        r_min = candidate;
      }
    }

    if (r_min > r_vox + config_.visibility_margin) {
      // 射线明确穿透该体素（命中后方墙面或飞入开放天空 inf）
      ++it->second.clear_streak;
      if (it->second.clear_streak >= config_.free_clear_hits && age >= config_.free_decay_time) {
        eraseVoxel(key, bounds);
        it = voxels_.erase(it);
        continue;
      }
    } else if (r_min < r_vox - config_.visibility_margin) {
      // 被更近物体遮挡，不计入穿透
      if (effective_occluded_decay > 0.0 && age >= effective_occluded_decay) {
        eraseVoxel(key, bounds);
        it = voxels_.erase(it);
        continue;
      }
    } else {
      // 深度一致，仍被实体占据
      it->second.last_seen_s = stamp_s;
      it->second.clear_streak = 0;
      if (it->second.hit_count < 1000) {
        ++it->second.hit_count;
      }
    }
    ++it;
  }

  return bounds;
}

DirtyBounds TemporalVoxelGrid::pruneOutside(double min_x, double min_y, double max_x, double max_y)
{
  DirtyBounds bounds;
  for (auto it = voxels_.begin(); it != voxels_.end(); ) {
    const double wx = (static_cast<double>(it->first.x) + 0.5) * config_.xy_resolution;
    const double wy = (static_cast<double>(it->first.y) + 0.5) * config_.xy_resolution;
    if (wx < min_x || wx > max_x || wy < min_y || wy > max_y) {
      eraseVoxel(it->first, bounds);
      it = voxels_.erase(it);
    } else {
      ++it;
    }
  }
  return bounds;
}

DirtyBounds TemporalVoxelGrid::clearBox(
  double min_x, double min_y, double max_x, double max_y, bool invert)
{
  DirtyBounds bounds;
  for (auto it = voxels_.begin(); it != voxels_.end(); ) {
    const double wx = (static_cast<double>(it->first.x) + 0.5) * config_.xy_resolution;
    const double wy = (static_cast<double>(it->first.y) + 0.5) * config_.xy_resolution;
    const bool inside = (wx >= min_x && wx <= max_x && wy >= min_y && wy <= max_y);
    if (inside != invert) {
      eraseVoxel(it->first, bounds);
      it = voxels_.erase(it);
    } else {
      ++it;
    }
  }
  return bounds;
}

void TemporalVoxelGrid::clear()
{
  voxels_.clear();
  columns_.clear();
}

}  // namespace my_nav2_costmap
