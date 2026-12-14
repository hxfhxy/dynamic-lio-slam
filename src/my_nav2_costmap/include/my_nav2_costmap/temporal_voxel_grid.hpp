#ifndef MY_NAV2_COSTMAP__TEMPORAL_VOXEL_GRID_HPP_
#define MY_NAV2_COSTMAP__TEMPORAL_VOXEL_GRID_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>

namespace my_nav2_costmap
{

struct VoxelKey
{
  int32_t x{0};
  int32_t y{0};
  int32_t z{0};

  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash
{
  size_t operator()(const VoxelKey & k) const noexcept
  {
    size_t h = std::hash<int32_t>{}(k.x);
    h ^= std::hash<int32_t>{}(k.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
    h ^= std::hash<int32_t>{}(k.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};

struct ColumnKey
{
  int32_t x{0};
  int32_t y{0};

  bool operator==(const ColumnKey & other) const
  {
    return x == other.x && y == other.y;
  }
};

struct ColumnKeyHash
{
  size_t operator()(const ColumnKey & k) const noexcept
  {
    size_t h = std::hash<int32_t>{}(k.x);
    h ^= std::hash<int32_t>{}(k.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};

struct VoxelState
{
  Eigen::Vector3d point{Eigen::Vector3d::Zero()};
  double last_seen_s{0.0};
  int clear_streak{0};
  int hit_count{1};
};

struct DirtyBounds
{
  bool dirty{false};
  double min_x{std::numeric_limits<double>::infinity()};
  double min_y{std::numeric_limits<double>::infinity()};
  double max_x{-std::numeric_limits<double>::infinity()};
  double max_y{-std::numeric_limits<double>::infinity()};

  void touch(double wx, double wy, double pad = 0.0)
  {
    dirty = true;
    min_x = std::min(min_x, wx - pad);
    min_y = std::min(min_y, wy - pad);
    max_x = std::max(max_x, wx + pad);
    max_y = std::max(max_y, wy + pad);
  }
};

// 稀疏 3D 时空体素网格：
//   - 用当前扫描构建球面深度图（含开放天空 inf 视锥），准确区分“被穿透的自由空间”与“被遮挡的静态物体”
//   - 解决无顶棚场景下向上射线飞向天空导致 Nav2 原生 VoxelLayer 无法清空动态行人残影的问题
//   - 同时保留桌底穿射下方射线时不误清上方桌面，以及近距高桌面超出仰角视场时不被误清
class TemporalVoxelGrid
{
public:
  struct Config
  {
    double xy_resolution{0.05};
    double z_resolution{0.10};
    double min_obstacle_height{0.25};
    double max_obstacle_height{1.50};
    double obstacle_min_range{0.10};
    double obstacle_max_range{3.0};
    double clear_max_range{3.5};
    double min_elevation_rad{-0.2618};
    double max_elevation_rad{0.2618};
    int num_az_bins{360};
    int num_el_bins{16};
    int az_neighbor_radius{1};
    double visibility_margin{0.20};
    double free_decay_time{0.25};
    int free_clear_hits{2};
    // <= 0 表示永不淘汰被遮挡或视野外的历史体素（适合 global_costmap 记忆静态桌椅）；
    // > 0 表示按时间自动淘汰（适合 local_costmap 滚动窗口）
    double occluded_decay_time{0.0};
    // 剔除落在机器人自身矩形盒内的点（传感器系，留空不启用）
    bool filter_self_box{false};
    Eigen::Vector3d self_min{-0.32, -0.23, -0.30};
    Eigen::Vector3d self_max{0.18, 0.23, 0.40};
  };

  explicit TemporalVoxelGrid(const Config & config);

  DirtyBounds integrateScan(
    double stamp_s,
    const Eigen::Isometry3d & world_from_sensor,
    const std::vector<Eigen::Vector3d> & sensor_points,
    const Eigen::Isometry3d * base_from_sensor = nullptr);

  DirtyBounds pruneOutside(double min_x, double min_y, double max_x, double max_y);
  DirtyBounds clearBox(double min_x, double min_y, double max_x, double max_y, bool invert);
  void clear();

  size_t voxelCount() const {return voxels_.size();}
  size_t columnCount() const {return columns_.size();}
  const std::unordered_map<VoxelKey, VoxelState, VoxelKeyHash> & voxels() const {return voxels_;}
  const std::unordered_map<ColumnKey, int, ColumnKeyHash> & columns() const {return columns_;}
  const Config & config() const {return config_;}

private:
  int azBin(double az) const;
  void eraseVoxel(const VoxelKey & key, DirtyBounds & bounds);

  Config config_;
  std::unordered_map<VoxelKey, VoxelState, VoxelKeyHash> voxels_;
  std::unordered_map<ColumnKey, int, ColumnKeyHash> columns_;
  std::vector<float> range_image_;
};

}  // namespace my_nav2_costmap

#endif  // MY_NAV2_COSTMAP__TEMPORAL_VOXEL_GRID_HPP_
