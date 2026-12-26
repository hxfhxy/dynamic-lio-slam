#ifndef MY_NAV2_MAPPING__MAPPING_SESSION_HPP_
#define MY_NAV2_MAPPING__MAPPING_SESSION_HPP_

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "dynamic_voxel_mapping/voxel_map.hpp"
#include "my_nav2_mapping/loop_closure_detector.hpp"
#include "my_nav2_mapping/pose_graph_optimizer.hpp"

namespace my_nav2_mapping
{
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

struct Keyframe
{
  uint64_t id{0};
  int64_t stamp_ns{0};
  std::string sensor_frame;
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};  // T_mapping_sensor (原始里程计位姿)
  Cloud::ConstPtr cloud;
};

struct ArchivedKeyframe
{
  uint64_t id;
  int64_t stamp_ns;
  std::string sensor_frame;
  Eigen::Isometry3d pose;
  std::filesystem::path directory;
};

struct MapData
{
  std::string frame;
  double voxel_leaf{0.1};
  Cloud::Ptr cloud;
  std::vector<ArchivedKeyframe> keyframes;
  bool remove_dynamic_voxels{false};
  uint64_t min_voxel_points{1};
  size_t revision{0};  // Increases whenever PGO changes previously archived poses.
};

struct LoopClosureEvent
{
  size_t loop_count{0};
  size_t from_id{0};
  size_t to_id{0};
  double sc_distance{0.0};
  double inlier_ratio{0.0};
  double fitness_rmse{0.0};
  int pgo_iterations{0};
  bool pgo_converged{false};
  double max_pose_correction_m{0.0};
  double initial_cost{0.0};
  double final_cost{0.0};
};

// 全局体素按空间增长；关键帧点云逐帧落盘，内存保留位姿与文件索引。
// 启用回环检测时，内部运行 Scan Context + GICP 几何验证、6-DoF SE(3) 位姿图优化与全局体素地图在线重建。
class MappingSession
{
public:
  MappingSession(std::string frame, double voxel_leaf, size_t max_voxels,
    const std::filesystem::path & archive_directory, bool remove_dynamic_voxels = false,
    uint64_t min_voxel_points = 1, bool enable_loop_closure = false,
    LoopClosureConfig loop_config = LoopClosureConfig{},
    PoseGraphOptions pgo_options = PoseGraphOptions{}, bool defer_projection = false);
  void add(const Keyframe & frame);
  MapData data() const;
  // Pose snapshot only. Immutable PCD files can be projected off the ingestion thread.
  MapData history() const;
  size_t pointCount() const {return projection_.grid.size();}
  const std::vector<ArchivedKeyframe> & keyframes() const {return keyframes_;}
  const std::filesystem::path & directory() const {return directory_;}
  const std::vector<LoopMatch> & loopClosures() const {return loop_closures_;}
  const Eigen::Isometry3d & mapFromOdom() const {return map_from_odom_;}
  std::optional<LoopClosureEvent> consumeLastLoopEvent();
  static Matrix6d loopInformation(
    double fitness_rmse, const PoseGraphOptions & options,
    const Eigen::Matrix3d & translation_scale = Eigen::Matrix3d::Identity(),
    const Eigen::Matrix3d & rotation_scale = Eigen::Matrix3d::Identity());
  // Reconstruct the display cloud from existing sensor poses without creating a session on disk.
  static Cloud::Ptr archiveCloud(const MapData & archive, size_t max_points, uint64_t min_points);

public:
  // One owner per projection. Incremental between loop closures, replayed in
  // timestamp order when the pose graph changes. Never reads mutable pose.yaml.
  class Projection
  {
  public:
    Projection() = default;
    Projection(Projection &&) = default;
    Projection & operator=(Projection &&) = default;
    Projection(const Projection &) = delete;
    Projection & operator=(const Projection &) = delete;
    Cloud::Ptr render(const MapData & history, size_t limit);
  private:
    friend class MappingSession;
    dynamic_voxel_mapping::VoxelMap grid;
    size_t revision{0};
    std::filesystem::path origin;
  };

private:
  void optimizeAndRebuild(const LoopMatch & match);

  std::string frame_;
  double voxel_leaf_;
  size_t max_voxels_;
  bool remove_dynamic_voxels_{false};
  uint64_t min_voxel_points_{1};
  std::filesystem::path directory_;
  bool defer_projection_;
  Projection projection_;
  std::vector<ArchivedKeyframe> keyframes_;
  std::vector<Eigen::Isometry3d> raw_odom_poses_;
  std::vector<double> cumulative_distances_;
  Eigen::Isometry3d map_from_odom_{Eigen::Isometry3d::Identity()};
  std::unique_ptr<LoopClosureDetector> loop_detector_;
  PoseGraphOptions pgo_options_;
  std::vector<LoopMatch> loop_closures_;
  std::optional<LoopClosureEvent> last_loop_event_;
};

// Snapshot directories are immutable: an existing destination is never overwritten.
std::filesystem::path saveSnapshot(const MapData & data, const std::filesystem::path & destination);
MapData loadMap(const std::filesystem::path & path, const std::string & fallback_frame,
  size_t max_points, uint64_t min_points = 1, bool remove_dynamic = false);
}  // namespace my_nav2_mapping
#endif
