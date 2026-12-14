#ifndef MY_NAV2_COSTMAP__STATIC_DYNAMIC_FILTER_HPP_
#define MY_NAV2_COSTMAP__STATIC_DYNAMIC_FILTER_HPP_

#include <cstdint>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>

namespace my_nav2_costmap
{

struct DynamicCluster
{
  uint64_t id{0};
  double cx{0.0};
  double cy{0.0};
  double cz{0.5};
  double radius{0.25};
  double vx{0.0};
  double vy{0.0};
  bool confirmed{false};
};

struct FilterResult
{
  // 每个输入点对应一个标记：true 表示动态障碍点，false 表示静态环境点
  std::vector<uint8_t> is_dynamic;
  // 当前确认的动态目标聚类（位于 odom 世界系）
  std::vector<DynamicCluster> dynamic_clusters;
};

// 源头动静分离核心算法（Dynablox 自由空间一致性 + 2D 网格聚类 + 多帧质心速度跟踪）：
//   1. 在 odom 系维护局部 3D 自由空间证据体素（射线严格穿透且未曾稳定被占的格记为 ever-free）
//   2. 对高于地面的点云做快速网格连通聚类，排除大型墙体/书架，对紧凑聚类结合“落入自由空间占比”
//      与“多帧质心速度/位移”判定动态目标，并保留短时折返记忆防止掉头瞬间漏进静态图
//   3. 输出每个点的动静掩码与动态目标包络圆柱（含脚踝底座高度），供静态点云、静态激光、
//      GICP 子地图、3D 建图与局部动态层统一分流使用
class StaticDynamicFilter
{
public:
  struct Config
  {
    double voxel_xy{0.12};
    // 4.0 m 内 16 线雷达垂直环间距 <= 0.14 m < voxel_z (0.16 m)，确保静态书架/墙体无环间缝隙误判
    double voxel_z{0.16};
    double cluster_cell_xy{0.14};
    double min_cluster_z{0.14};
    double max_cluster_z{1.50};
    // 动态圆柱包络向下覆盖到 0.03 m，连带剥离行人底座脚踝点云，避免 3D 建图留脚印
    double dynamic_mask_min_z{0.03};
    double min_range{0.30};
    double max_range{4.0};
    double free_ray_max_range{5.0};
    double free_ray_clearance{0.35};
    int ray_stride{1};
    double map_window_radius{10.0};
    // 腐蚀自由空间（3x3x3 邻域无静态占格且自身自由穿透 >= min_free_count）
    int min_free_count{5};
    // 紧凑聚类判定为动态目标的尺寸上限与腐蚀自由空间种子占比
    int min_cluster_points{8};
    double max_cluster_diameter{0.85};
    double min_seed_fraction{0.50};
    // 多帧速度跟踪判定阈值（要求连续移动帧 + 离开起点 >= 0.40 m 且起点腾空，彻底杜绝静物视角抖动误判）
    double track_match_distance{0.45};
    double track_confirm_speed{0.16};
    double track_confirm_displacement{0.40};
    int track_confirm_frames{3};
    // 确认动态目标在折返/短暂停顿时的记忆保持时长
    double track_hold_time{2.5};
    double track_lost_timeout{0.60};
    double cluster_padding{0.12};
    bool filter_self_box{true};
    Eigen::Vector3d self_min{-0.32, -0.23, -0.30};
    Eigen::Vector3d self_max{0.18, 0.23, 0.40};
  };

  explicit StaticDynamicFilter(const Config & config);

  FilterResult processScan(
    double stamp_s,
    const Eigen::Isometry3d & odom_from_sensor,
    const std::vector<Eigen::Vector3d> & sensor_points,
    const Eigen::Isometry3d * base_from_sensor = nullptr);

  // 判断 odom 系下某 2D 点是否落在当前确认的动态障碍包络内（供 LaserScan 掩码使用）
  bool isPointInDynamicCluster(double wx, double wy, double extra_margin = 0.05) const;

  const std::vector<DynamicCluster> & activeDynamicClusters() const {return active_dynamic_;}
  void clear();

private:
  struct GridKey
  {
    int32_t x{0};
    int32_t y{0};
    int32_t z{0};
    bool operator==(const GridKey & o) const {return x == o.x && y == o.y && z == o.z;}
  };
  struct GridKeyHash
  {
    size_t operator()(const GridKey & k) const noexcept
    {
      size_t h = std::hash<int32_t>{}(k.x);
      h ^= std::hash<int32_t>{}(k.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
      h ^= std::hash<int32_t>{}(k.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
      return h;
    }
  };
  struct FreeVoxel
  {
    int free_count{0};
    int occ_count{0};
    double last_occ_s{-1e9};
  };
  struct Track
  {
    uint64_t id{0};
    double cx{0.0};
    double cy{0.0};
    double cz{0.5};
    double start_x{0.0};
    double start_y{0.0};
    double max_disp{0.0};
    double radius{0.25};
    double vx{0.0};
    double vy{0.0};
    double first_seen_s{0.0};
    double last_seen_s{0.0};
    double last_moving_s{-1e9};
    int moving_frames{0};
    bool confirmed_dynamic{false};
    bool locked_static{false};
  };

  bool isVoxelEverFree(int32_t gx, int32_t gy, int32_t gz) const;
  void updateFreeSpace(
    double stamp_s,
    double ground_z,
    const Eigen::Vector3d & sensor_origin,
    const std::vector<Eigen::Vector3d> & world_points,
    const std::vector<uint8_t> & valid_mask,
    const std::vector<uint8_t> & dynamic_mask);
  void pruneFreeMap(const Eigen::Vector3d & center);

  Config config_;
  std::unordered_map<GridKey, FreeVoxel, GridKeyHash> free_map_;
  std::vector<Track> tracks_;
  std::vector<DynamicCluster> active_dynamic_;
  uint64_t next_track_id_{1};
  double last_stamp_s_{-1.0};
};

}  // namespace my_nav2_costmap

#endif  // MY_NAV2_COSTMAP__STATIC_DYNAMIC_FILTER_HPP_
