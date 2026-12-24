#include "my_nav2_costmap/static_dynamic_filter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_set>

namespace my_nav2_costmap
{

namespace
{
struct Cell2D
{
  int32_t x{0};
  int32_t y{0};
  bool operator==(const Cell2D & o) const {return x == o.x && y == o.y;}
};

struct Cell2DHash
{
  size_t operator()(const Cell2D & c) const noexcept
  {
    size_t h = std::hash<int32_t>{}(c.x);
    h ^= std::hash<int32_t>{}(c.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};
}  // namespace

StaticDynamicFilter::StaticDynamicFilter(const Config & config)
: config_(config)
{
  config_.voxel_xy = std::max(0.05, config_.voxel_xy);
  config_.voxel_z = std::max(0.05, config_.voxel_z);
  config_.cluster_cell_xy = std::max(0.05, config_.cluster_cell_xy);
  config_.ray_stride = std::max(1, config_.ray_stride);
  config_.min_free_count = std::max(1, config_.min_free_count);
}

void StaticDynamicFilter::clear()
{
  free_map_.clear();
  tracks_.clear();
  active_dynamic_.clear();
  last_stamp_s_ = -1.0;
}

bool StaticDynamicFilter::isVoxelEverFree(int32_t gx, int32_t gy, int32_t gz) const
{
  auto it = free_map_.find(GridKey{gx, gy, gz});
  if (it == free_map_.end()) {
    return false;
  }
  const auto & v = it->second;
  if (v.free_count < config_.min_free_count || v.occ_count > 0) {
    return false;
  }
  // Dynablox 3x3x3 空间腐蚀：只有当自身及周围 26 个邻域体素均无静态占格时，才认定为“严格内部自由空间”，
  // 彻底杜绝桌腿、桌沿、椅背、书架拐角附近的擦边射线误判。
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        if (dx == 0 && dy == 0 && dz == 0) {continue;}
        auto nit = free_map_.find(GridKey{gx + dx, gy + dy, gz + dz});
        if (nit != free_map_.end() && nit->second.occ_count > 0) {
          return false;
        }
      }
    }
  }
  return true;
}

void StaticDynamicFilter::pruneFreeMap(const Eigen::Vector3d & center)
{
  const double r2 = config_.map_window_radius * config_.map_window_radius;
  for (auto it = free_map_.begin(); it != free_map_.end(); ) {
    const double wx = (static_cast<double>(it->first.x) + 0.5) * config_.voxel_xy;
    const double wy = (static_cast<double>(it->first.y) + 0.5) * config_.voxel_xy;
    const double dx = wx - center.x();
    const double dy = wy - center.y();
    if (dx * dx + dy * dy > r2) {
      it = free_map_.erase(it);
    } else {
      ++it;
    }
  }
}

void StaticDynamicFilter::updateFreeSpace(
  double stamp_s,
  double ground_z,
  const Eigen::Vector3d & sensor_origin,
  const std::vector<Eigen::Vector3d> & world_points,
  const std::vector<uint8_t> & valid_mask,
  const std::vector<uint8_t> & dynamic_mask)
{
  const double inv_xy = 1.0 / config_.voxel_xy;
  const double inv_z = 1.0 / config_.voxel_z;
  const double step = config_.voxel_xy;
  const double min_z = ground_z + config_.min_cluster_z;
  const double max_z = ground_z + config_.max_cluster_z;

  // Each cell contributes once per scan. Mark occupied cells first so they
  // always take precedence over free rays, including repeated beam crossings.
  // A bounded local bitmap avoids a hash lookup at every step of every beam.
  const double radius = std::ceil(config_.free_ray_max_range * inv_xy);
  const double height = std::ceil((max_z - min_z) * inv_z);
  const double side = 2 * radius + 3;
  const bool dense = radius >= 0 && height >= 0 && side * side * (height + 2) <= 8 * 1024 * 1024;
  const size_t width = dense ? static_cast<size_t>(side) : 0;
  const size_t depth = dense ? static_cast<size_t>(height + 2) : 0;
  const int64_t x0 = dense ? static_cast<int64_t>(std::floor(sensor_origin.x() * inv_xy) - radius - 1) : 0;
  const int64_t y0 = dense ? static_cast<int64_t>(std::floor(sensor_origin.y() * inv_xy) - radius - 1) : 0;
  const int64_t z0 = dense ? static_cast<int64_t>(std::floor(min_z * inv_z)) : 0;
  std::vector<uint8_t> visited(width * width * depth, 0);
  std::unordered_set<GridKey, GridKeyHash> outside;
  const auto first_visit = [&](const GridKey & key) {
      const size_t x = static_cast<size_t>(key.x - x0);
      const size_t y = static_cast<size_t>(key.y - y0);
      const size_t z = static_cast<size_t>(key.z - z0);
      if (x >= width || y >= width || z >= depth) {
        // Distant endpoints and configurations larger than the memory budget.
        return outside.insert(key).second;
      }
      auto & flag = visited[(x * width + y) * depth + z];
      if (flag) {return false;}
      flag = 1;
      return true;
    };

  // 1. 记录本帧被静态点占据的体素，防止薄桌腿/墙边缘被相邻射线误刷成自由空间
  for (size_t i = 0; i < world_points.size(); ++i) {
    if (!valid_mask[i] || dynamic_mask[i]) {
      continue;
    }
    const auto & wp = world_points[i];
    if (wp.z() < min_z || wp.z() > max_z) {
      continue;
    }
    const GridKey k{
      static_cast<int32_t>(std::floor(wp.x() * inv_xy)),
      static_cast<int32_t>(std::floor(wp.y() * inv_xy)),
      static_cast<int32_t>(std::floor(wp.z() * inv_z))
    };
    if (first_visit(k)) {
      auto & cell = free_map_[k];
      if (cell.occ_count < 100) {
        ++cell.occ_count;
      }
      cell.last_occ_s = stamp_s;
    }
  }

  // 2. 沿每条（按步长抽样的）有效射线推进，将端点前方的悬空体素记入自由空间证据
  for (size_t i = 0; i < world_points.size(); i += static_cast<size_t>(config_.ray_stride)) {
    if (!valid_mask[i]) {
      continue;
    }
    const Eigen::Vector3d diff = world_points[i] - sensor_origin;
    const double dist = diff.norm();
    const double max_d = std::min(dist - config_.free_ray_clearance, config_.free_ray_max_range);
    if (max_d <= config_.min_range) {
      continue;
    }
    const Eigen::Vector3d dir = diff / dist;
    for (double d = config_.min_range + 0.10; d < max_d; d += step) {
      const Eigen::Vector3d p = sensor_origin + dir * d;
      if (p.z() < min_z || p.z() > max_z) {
        continue;
      }
      const GridKey k{
        static_cast<int32_t>(std::floor(p.x() * inv_xy)),
        static_cast<int32_t>(std::floor(p.y() * inv_xy)),
        static_cast<int32_t>(std::floor(p.z() * inv_z))
      };
      if (first_visit(k)) {
        auto & cell = free_map_[k];
        // 若某格历史上只被短暂占过（例如首帧行人的出生点），连续被清空且距上次占据超 1.5s 后才允许洗白
        if (cell.occ_count > 0 && cell.occ_count <= 3 && (stamp_s - cell.last_occ_s) > 1.5) {
          if (cell.free_count >= 10) {
            cell.occ_count = 0;
          }
        }
        if (cell.free_count < 60) {
          ++cell.free_count;
        }
      }
    }
  }
}

FilterResult StaticDynamicFilter::processScan(
  double stamp_s,
  const Eigen::Isometry3d & odom_from_sensor,
  const std::vector<Eigen::Vector3d> & sensor_points,
  const Eigen::Isometry3d * base_from_sensor)
{
  FilterResult result;
  const size_t n = sensor_points.size();
  result.is_dynamic.assign(n, 0);

  if (last_stamp_s_ > 0.0 && stamp_s + 1.0 < last_stamp_s_) {
    clear();
  }
  const double dt = (last_stamp_s_ > 0.0) ? std::max(0.0, stamp_s - last_stamp_s_) : 0.0;
  last_stamp_s_ = stamp_s;

  std::vector<Eigen::Vector3d> world_points(n, Eigen::Vector3d::Zero());
  std::vector<uint8_t> valid_mask(n, 0);
  std::vector<uint8_t> point_seed(n, 0);

  const double inv_vxy = 1.0 / config_.voxel_xy;
  const double inv_vz = 1.0 / config_.voxel_z;
  const double inv_cxy = 1.0 / config_.cluster_cell_xy;
  // 6-DoF 上下坡/进楼时按当前底盘高度做相对高度判断，避免绝对 odom.z 变化导致动态检测失明
  const double ground_z = (base_from_sensor != nullptr) ?
    (odom_from_sensor * base_from_sensor->inverse()).translation().z() : 0.0;
  const double cluster_min_z = ground_z + config_.min_cluster_z;
  const double cluster_max_z = ground_z + config_.max_cluster_z;
  const double mask_min_z = ground_z + config_.dynamic_mask_min_z;

  // 1. 转换到 odom 系，筛选非地面聚类点、统计水平方位最大可视距离，并标记落入历史自由空间的种子点
  std::unordered_map<Cell2D, std::vector<size_t>, Cell2DHash> cell_points;
  cell_points.reserve(n / 6 + 64);
  const Eigen::Vector2d sensor_xy = odom_from_sensor.translation().head<2>();
  std::array<double, 360> azimuth_max_r;
  azimuth_max_r.fill(0.0);
  const double cluster_halo_range = config_.max_range + 1.5;

  for (size_t i = 0; i < n; ++i) {
    const auto & pt = sensor_points[i];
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
    if (r < config_.min_range) {
      continue;
    }
    const Eigen::Vector3d wp = odom_from_sensor * pt;
    world_points[i] = wp;
    valid_mask[i] = 1;

    if (wp.z() < cluster_min_z || wp.z() > cluster_max_z) {
      continue;
    }

    const double dx_s = wp.x() - sensor_xy.x();
    const double dy_s = wp.y() - sensor_xy.y();
    const double r_xy = std::hypot(dx_s, dy_s);
    const double ang = std::atan2(dy_s, dx_s);
    int az_bin = static_cast<int>(std::floor((ang + M_PI) * (180.0 / M_PI))) % 360;
    if (az_bin < 0) {az_bin += 360;}
    if (r_xy > azimuth_max_r[static_cast<size_t>(az_bin)]) {
      azimuth_max_r[static_cast<size_t>(az_bin)] = r_xy;
    }

    // 聚类范围外扩 1.5m，保证跨越 max_range 边界的长书架/墙体保持连通，不会被量程截断成伪紧凑小块
    if (r > cluster_halo_range) {
      continue;
    }
    if (r <= config_.max_range) {
      const int32_t gx = static_cast<int32_t>(std::floor(wp.x() * inv_vxy));
      const int32_t gy = static_cast<int32_t>(std::floor(wp.y() * inv_vxy));
      const int32_t gz = static_cast<int32_t>(std::floor(wp.z() * inv_vz));
      if (isVoxelEverFree(gx, gy, gz)) {
        point_seed[i] = 1;
      }
    }
    const Cell2D c{
      static_cast<int32_t>(std::floor(wp.x() * inv_cxy)),
      static_cast<int32_t>(std::floor(wp.y() * inv_cxy))
    };
    cell_points[c].push_back(i);
  }

  // 2. 8-邻域 2D 网格连通分量聚类（提取紧凑候选目标，同时对贴墙行人抽离其内部自由空间种子团）
  struct ObservedBlob
  {
    double cx{0.0};
    double cy{0.0};
    double cz{0.5};
    double radius{0.25};
    double seed_fraction{0.0};
    bool is_seed_subblob{false};
  };
  std::vector<ObservedBlob> blobs;
  std::unordered_set<Cell2D, Cell2DHash> visited_cells;
  visited_cells.reserve(cell_points.size());

  for (const auto & kv : cell_points) {
    if (visited_cells.count(kv.first) > 0) {
      continue;
    }
    std::queue<Cell2D> q;
    std::vector<size_t> comp_indices;
    q.push(kv.first);
    visited_cells.insert(kv.first);
    while (!q.empty()) {
      const Cell2D cur = q.front();
      q.pop();
      const auto & pts = cell_points.at(cur);
      comp_indices.insert(comp_indices.end(), pts.begin(), pts.end());
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const Cell2D nb{cur.x + dx, cur.y + dy};
          if (visited_cells.count(nb) == 0 && cell_points.count(nb) > 0) {
            visited_cells.insert(nb);
            q.push(nb);
          }
        }
      }
    }

    if (static_cast<int>(comp_indices.size()) < config_.min_cluster_points) {
      continue;
    }

    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double min_z = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();
    double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    int seed_cnt = 0;
    for (size_t idx : comp_indices) {
      const auto & wp = world_points[idx];
      min_x = std::min(min_x, wp.x());
      min_y = std::min(min_y, wp.y());
      min_z = std::min(min_z, wp.z());
      max_x = std::max(max_x, wp.x());
      max_y = std::max(max_y, wp.y());
      max_z = std::max(max_z, wp.z());
      sum_x += wp.x();
      sum_y += wp.y();
      sum_z += wp.z();
      seed_cnt += point_seed[idx];
    }
    const double span_x = max_x - min_x;
    const double span_y = max_y - min_y;
    const double diameter = std::hypot(span_x, span_y);

    if (diameter <= config_.max_cluster_diameter) {
      // 真实落地动态目标（行人/推车）必须具有低矮下肢点且具备足够垂向跨度，
      // 彻底过滤悬空桌面沿、台灯、平板支架等高处薄片在雷达 +15° 视锥切割下的伪移动聚类。
      const bool grounded_vertical_body = ((min_z - ground_z) <= 0.45) && ((max_z - min_z) >= 0.20);
      if (grounded_vertical_body) {
        const double inv_cnt = 1.0 / static_cast<double>(comp_indices.size());
        ObservedBlob b;
        b.cx = sum_x * inv_cnt;
        b.cy = sum_y * inv_cnt;
        b.cz = sum_z * inv_cnt;
        if (std::hypot(b.cx - sensor_xy.x(), b.cy - sensor_xy.y()) <= config_.max_range - 0.10) {
          b.radius = std::max(0.18, 0.5 * diameter);
          b.seed_fraction = static_cast<double>(seed_cnt) * inv_cnt;
          blobs.push_back(b);
        }
      }
    } else if (seed_cnt >= std::max(18, 2 * config_.min_cluster_points)) {
      // 行人贴近静态书架/墙体时，仅在自由空间种子点充足、落地垂向形态合理且局部种子占比达标时抽离
      double s_min_x = std::numeric_limits<double>::infinity();
      double s_min_y = std::numeric_limits<double>::infinity();
      double s_min_z = std::numeric_limits<double>::infinity();
      double s_max_x = -std::numeric_limits<double>::infinity();
      double s_max_y = -std::numeric_limits<double>::infinity();
      double s_max_z = -std::numeric_limits<double>::infinity();
      double sx = 0.0, sy = 0.0, sz = 0.0;
      for (size_t idx : comp_indices) {
        if (!point_seed[idx]) {continue;}
        const auto & wp = world_points[idx];
        s_min_x = std::min(s_min_x, wp.x());
        s_min_y = std::min(s_min_y, wp.y());
        s_min_z = std::min(s_min_z, wp.z());
        s_max_x = std::max(s_max_x, wp.x());
        s_max_y = std::max(s_max_y, wp.y());
        s_max_z = std::max(s_max_z, wp.z());
        sx += wp.x();
        sy += wp.y();
        sz += wp.z();
      }
      const double s_diam = std::hypot(s_max_x - s_min_x, s_max_y - s_min_y);
      const bool s_grounded = ((s_min_z - ground_z) <= 0.45) && ((s_max_z - s_min_z) >= 0.20);
      if (s_grounded && s_diam >= 0.16 && s_diam <= config_.max_cluster_diameter) {
        const double inv_s = 1.0 / static_cast<double>(seed_cnt);
        const double scx = sx * inv_s;
        const double scy = sy * inv_s;
        const double local_r = std::max(0.25, 0.5 * s_diam + 0.08);
        int local_total = 0;
        for (size_t idx : comp_indices) {
          const auto & wp = world_points[idx];
          const double dx = wp.x() - scx;
          const double dy = wp.y() - scy;
          if (dx * dx + dy * dy <= local_r * local_r) {
            ++local_total;
          }
        }
        const double local_seed_frac =
          static_cast<double>(seed_cnt) / static_cast<double>(std::max(local_total, 1));
        if (local_seed_frac >= config_.min_seed_fraction) {
          ObservedBlob b;
          b.cx = scx;
          b.cy = scy;
          b.cz = sz * inv_s;
          b.radius = std::max(0.20, 0.5 * s_diam);
          b.seed_fraction = local_seed_frac;
          b.is_seed_subblob = true;
          blobs.push_back(b);
        }
      }
    }
  }

  // 3. 多帧最近邻跟踪（融合“自由空间穿透证据”与“质心持续运动速度”，并在折返时保持记忆）
  std::vector<uint8_t> track_matched(tracks_.size(), 0);
  std::vector<uint8_t> blob_matched(blobs.size(), 0);

  for (size_t bi = 0; bi < blobs.size(); ++bi) {
    const auto & b = blobs[bi];
    int best_ti = -1;
    double best_d = config_.track_match_distance;
    for (size_t ti = 0; ti < tracks_.size(); ++ti) {
      if (track_matched[ti]) {continue;}
      const auto & tr = tracks_[ti];
      const double pred_x = tr.cx + tr.vx * std::min(dt, 0.25);
      const double pred_y = tr.cy + tr.vy * std::min(dt, 0.25);
      const double d = std::hypot(b.cx - pred_x, b.cy - pred_y);
      if (d < best_d) {
        best_d = d;
        best_ti = static_cast<int>(ti);
      }
    }
    if (best_ti >= 0) {
      auto & tr = tracks_[static_cast<size_t>(best_ti)];
      track_matched[static_cast<size_t>(best_ti)] = 1;
      blob_matched[bi] = 1;
      const double tdt = std::max(0.02, stamp_s - tr.last_seen_s);
      const double inst_vx = (b.cx - tr.cx) / tdt;
      const double inst_vy = (b.cy - tr.cy) / tdt;
      const double alpha = 0.45;
      tr.vx = alpha * inst_vx + (1.0 - alpha) * tr.vx;
      tr.vy = alpha * inst_vy + (1.0 - alpha) * tr.vy;
      tr.cx = b.cx;
      tr.cy = b.cy;
      tr.cz = b.cz;
      tr.radius = std::max(0.20, 0.5 * tr.radius + 0.5 * b.radius);
      tr.last_seen_s = stamp_s;

      const double speed = std::hypot(tr.vx, tr.vy);
      const double disp = std::hypot(tr.cx - tr.start_x, tr.cy - tr.start_y);
      tr.max_disp = std::max(tr.max_disp, disp);
      if (speed >= config_.track_confirm_speed) {
        ++tr.moving_frames;
      } else {
        tr.moving_frames = std::max(0, tr.moving_frames - 1);
      }
      const bool free_space_hit = b.seed_fraction >= config_.min_seed_fraction;
      // 几何可视性腾空校验：起点不仅需从当前点云消失，还必须满足以下之一：
      //   1) 射线已真正穿透起点打到其后方（彻底排除被前景书架遮挡产生的“墙缝视差滑动”误检）；
      //   2) 目标沿同一视线方向径向逼近机器人（自身遮挡起点，涵盖无先验自由空间的径向走近行人）。
      bool origin_vacated = false;
      if (disp >= config_.track_confirm_displacement) {
        const Cell2D sc{
          static_cast<int32_t>(std::floor(tr.start_x * inv_cxy)),
          static_cast<int32_t>(std::floor(tr.start_y * inv_cxy))
        };
        if (cell_points.count(sc) == 0) {
          const double sdx = tr.start_x - sensor_xy.x();
          const double sdy = tr.start_y - sensor_xy.y();
          const double r_start = std::hypot(sdx, sdy);
          const double ang_start = std::atan2(sdy, sdx);
          const double ndx = tr.cx - sensor_xy.x();
          const double ndy = tr.cy - sensor_xy.y();
          const double r_now = std::hypot(ndx, ndy);
          const double ang_now = std::atan2(ndy, ndx);

          int bin_s = static_cast<int>(std::floor((ang_start + M_PI) * (180.0 / M_PI))) % 360;
          if (bin_s < 0) {bin_s += 360;}
          double ray_r = 0.0;
          for (int db = -1; db <= 1; ++db) {
            const int bidx = (bin_s + db + 360) % 360;
            ray_r = std::max(ray_r, azimuth_max_r[static_cast<size_t>(bidx)]);
          }
          const bool start_seen_through =
            (r_start <= config_.max_range - 0.15) && (ray_r > r_start + 0.18);
          const double d_ang =
            std::atan2(std::sin(ang_now - ang_start), std::cos(ang_now - ang_start));
          const bool self_occluding_approach =
            (std::abs(d_ang) <= 0.28) && (r_now <= r_start - 0.25) &&
            (r_now <= config_.max_range - 0.15);
          origin_vacated = start_seen_through || self_occluding_approach;
        }
      }
      const bool motion_hit =
        (tr.moving_frames >= config_.track_confirm_frames &&
        speed >= config_.track_confirm_speed &&
        disp >= config_.track_confirm_displacement && origin_vacated);
      if (motion_hit) {
        tr.locked_static = false;
        tr.confirmed_dynamic = true;
        tr.last_moving_s = stamp_s;
      } else if (!tr.locked_static && free_space_hit) {
        // 仅凭自由空间种子触发的目标：
        //   - 若几乎整体落入严格腐蚀自由空间（>= 0.85），允许首帧立即触发，并在 0.55s 内校验是否真正发生位移；
        //   - 若仅部分重合（0.50 ~ 0.85，常见于静态桌腿/椅角擦边），需先看到真实微动（speed >= 0.12 且 disp >= 0.04），
        //     若静止超过 0.35s 直接锁为静态家具，彻底消除静态家具的短暂误检脉冲与正反馈闭环。
        const bool strong_seed = b.seed_fraction >= 0.65;
        const bool early_motion = (speed >= 0.12 && tr.max_disp >= 0.04);
        if (tr.max_disp >= 0.18 || early_motion) {
          tr.confirmed_dynamic = true;
          tr.last_moving_s = stamp_s;
        } else if (strong_seed && (stamp_s - tr.first_seen_s) <= 0.55) {
          tr.confirmed_dynamic = true;
          tr.last_moving_s = stamp_s;
        } else if ((stamp_s - tr.first_seen_s) > (strong_seed ? 0.55 : 0.35)) {
          tr.confirmed_dynamic = false;
          tr.locked_static = true;
        }
      } else if (tr.confirmed_dynamic && (stamp_s - tr.last_moving_s) > config_.track_hold_time) {
        tr.confirmed_dynamic = false;
      }
    }
  }

  for (size_t bi = 0; bi < blobs.size(); ++bi) {
    if (blob_matched[bi]) {continue;}
    const auto & b = blobs[bi];
    Track tr;
    tr.id = next_track_id_++;
    tr.cx = b.cx;
    tr.cy = b.cy;
    tr.cz = b.cz;
    tr.start_x = b.cx;
    tr.start_y = b.cy;
    tr.radius = b.radius;
    tr.first_seen_s = stamp_s;
    tr.last_seen_s = stamp_s;
    if (b.seed_fraction >= 0.65) {
      tr.confirmed_dynamic = true;
      tr.last_moving_s = stamp_s;
    }
    tracks_.push_back(tr);
  }

  // 清理超时消失的轨迹，导出本帧确认的动态目标圆柱
  active_dynamic_.clear();
  for (auto it = tracks_.begin(); it != tracks_.end(); ) {
    if ((stamp_s - it->last_seen_s) > config_.track_lost_timeout) {
      it = tracks_.erase(it);
      continue;
    }
    if (it->confirmed_dynamic) {
      DynamicCluster dc;
      dc.id = it->id;
      dc.cx = it->cx;
      dc.cy = it->cy;
      dc.cz = it->cz;
      dc.radius = it->radius;
      dc.vx = it->vx;
      dc.vy = it->vy;
      dc.confirmed = true;
      active_dynamic_.push_back(dc);
    }
    ++it;
  }

  // 4. 生成逐点动静掩码（连带剥离行人低矮底座/脚踝点云）
  for (size_t i = 0; i < n; ++i) {
    if (!valid_mask[i]) {
      continue;
    }
    const auto & wp = world_points[i];
    if (wp.z() < mask_min_z || wp.z() > cluster_max_z) {
      continue;
    }
    for (const auto & dc : active_dynamic_) {
      const double r_pad = dc.radius + config_.cluster_padding;
      const double dx = wp.x() - dc.cx;
      const double dy = wp.y() - dc.cy;
      if (dx * dx + dy * dy <= r_pad * r_pad) {
        result.is_dynamic[i] = 1;
        break;
      }
    }
  }

  // 5. 用本帧（剔除动态点后的静态占格 + 全部射线自由通道）更新局部 3D 自由空间地图
  updateFreeSpace(stamp_s, ground_z, odom_from_sensor.translation(), world_points, valid_mask, result.is_dynamic);
  pruneFreeMap(odom_from_sensor.translation());

  result.dynamic_clusters = active_dynamic_;
  return result;
}

bool StaticDynamicFilter::isPointInDynamicCluster(double wx, double wy, double extra_margin) const
{
  for (const auto & dc : active_dynamic_) {
    const double r = dc.radius + config_.cluster_padding + extra_margin;
    const double dx = wx - dc.cx;
    const double dy = wy - dc.cy;
    if (dx * dx + dy * dy <= r * r) {
      return true;
    }
  }
  return false;
}

}  // namespace my_nav2_costmap
