#ifndef MY_NAV2_MAPPING__LOOP_CLOSURE_DETECTOR_HPP_
#define MY_NAV2_MAPPING__LOOP_CLOSURE_DETECTOR_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace my_nav2_mapping
{

struct ScanContextDescriptor
{
  int num_rings{20};
  int num_sectors{60};
  Eigen::MatrixXd matrix;     // num_rings x num_sectors 最大偏移高度图
  Eigen::VectorXd ring_key;   // num_rings 旋转不变环均值向量
  Eigen::VectorXd sector_key; // num_sectors 扇区均值向量
};

struct LoopClosureConfig
{
  // Scan Context 参数
  int sc_num_rings{20};
  int sc_num_sectors{60};
  double sc_min_range{1.5};
  double sc_max_range{45.0};
  double sc_height_offset{2.0};
  double sc_max_height{12.0};
  int sc_top_k{15};
  // 空间半径召回内的最大 SC 距离；默认关闭无界全局召回，避免相似平行街区跨百米误匹配
  double sc_max_distance{0.45};
  double sc_global_max_distance{0.20};
  bool enable_sc_global_recall{false};
  double max_drift_ratio_xy{0.06};

  // 时空隔离与冷却
  size_t min_keyframe_gap{30};
  double min_travel_distance{35.0};
  size_t cooldown_keyframes{8};
  double search_radius_xy{18.0};
  int submap_half_window{5};

  // GICP 几何验证与严格防误回环门控
  double gicp_voxel_leaf{0.35};
  double gicp_max_correspondence_distance{2.5};
  int gicp_max_iterations{40};
  int gicp_num_threads{4};
  double verify_inlier_distance{0.80};
  double min_inlier_ratio{0.62};
  double max_fitness_rmse{0.30};
  double max_tilt_rad{0.30};  // ~17 deg
  // 空间半径召回内允许的最大相对航向偏差（rad），拒绝对称隧道/走廊反向重访产生的 180° 翻转误匹配
  double max_yaw_diff_rad{0.7854};  // 45 deg

  // 反向重访双侧空间子图回环与 GICP 退化方向自适应信息矩阵
  bool enable_submap_revisit{true};
  double submap_spatial_radius{22.0};
  size_t submap_attempt_stride{5};
  double submap_revisit_min_yaw_rad{1.5708};  // 90 deg
  double degeneracy_ratio_thresh{0.08};
};

struct LoopMatch
{
  size_t from_id{0};   // 历史关键帧索引 j
  size_t to_id{0};     // 当前关键帧索引 i
  // 几何验证得到的相对位姿 T_from_to = T_j^{-1} * T_i
  Eigen::Isometry3d relative_pose{Eigen::Isometry3d::Identity()};
  double sc_distance{1.0};
  double inlier_ratio{0.0};
  double fitness_rmse{0.0};
  // 在 to (source) 局部坐标系下的各向异性退化缩放矩阵（良态几何时为单位阵）
  Eigen::Matrix3d translation_info_scale{Eigen::Matrix3d::Identity()};
  Eigen::Matrix3d rotation_info_scale{Eigen::Matrix3d::Identity()};
};

// 计算点云（传感器系）的 Scan Context 极坐标描述子
ScanContextDescriptor computeScanContext(
  const pcl::PointCloud<pcl::PointXYZ> & cloud,
  const LoopClosureConfig & config);

// 计算两个 Scan Context 的最小列余弦距离（[0, 1]，越小越相似）及对应的偏航角初值 yaw_target_from_query
std::pair<double, double> compareScanContext(
  const ScanContextDescriptor & target,
  const ScanContextDescriptor & query);

// 结合 XY 空间半径、Scan Context 全局召回与多关键帧子图 small_gicp 几何验证的回环检测器
class LoopClosureDetector
{
public:
  explicit LoopClosureDetector(LoopClosureConfig config = LoopClosureConfig{});

  // 注册新关键帧（缓存降采样点云与 Scan Context 描述子，要求与 keyframes 索引一一对应）
  void addKeyframe(const pcl::PointCloud<pcl::PointXYZ> & cloud);

  // 为当前关键帧 cur_idx 检测已验证的回环匹配
  std::optional<LoopMatch> detect(
    size_t cur_idx,
    const std::vector<Eigen::Isometry3d> & poses,
    const std::vector<double> & cumulative_distances);

  size_t size() const {return descriptors_.size();}
  const LoopClosureConfig & config() const {return config_;}

  // Shared, read-only registration primitives for localization against a frozen archive.
  const ScanContextDescriptor & descriptor(size_t index) const {return descriptors_.at(index);}
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;

  static Cloud::Ptr voxelDownsample(const Cloud & input, double leaf);
  Cloud::Ptr buildCandidateSubmap(
    size_t candidate_idx,
    size_t max_allowed_idx,
    const std::vector<Eigen::Isometry3d> & poses) const;

  Cloud::Ptr buildSpatialSubmap(
    size_t center_idx,
    size_t min_allowed_idx,
    size_t max_allowed_idx,
    const std::vector<Eigen::Isometry3d> & poses,
    double spatial_radius,
    double leaf,
    size_t * num_frames = nullptr) const;

  bool verifyWithGicp(
    const Cloud::Ptr & target_submap,
    const Cloud::Ptr & query_cloud,
    const Eigen::Isometry3d & init_guess,
    Eigen::Isometry3d & refined_pose,
    double & inlier_ratio,
    double & fitness_rmse,
    Eigen::Matrix<double, 6, 6> * final_hessian = nullptr,
    bool allow_degenerate_submap = false) const;

private:
  LoopClosureConfig config_;
  std::vector<ScanContextDescriptor> descriptors_;
  std::vector<Cloud::Ptr> cached_clouds_;
  size_t last_loop_idx_{0};
  bool has_detected_loop_{false};
  size_t last_submap_attempt_idx_{0};
  bool has_submap_attempt_{false};
};

}  // namespace my_nav2_mapping
#endif  // MY_NAV2_MAPPING__LOOP_CLOSURE_DETECTOR_HPP_
