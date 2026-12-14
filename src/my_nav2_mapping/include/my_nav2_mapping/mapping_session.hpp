#ifndef MY_NAV2_MAPPING__MAPPING_SESSION_HPP_
#define MY_NAV2_MAPPING__MAPPING_SESSION_HPP_

#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace my_nav2_mapping
{
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

struct Keyframe
{
  uint64_t id{0};
  int64_t stamp_ns{0};
  std::string sensor_frame;
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};  // T_mapping_sensor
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
};

// 全局体素按空间增长；关键帧点云逐帧落盘，内存只保留位姿和文件索引。
class MappingSession
{
public:
  MappingSession(std::string frame, double voxel_leaf, size_t max_voxels,
    const std::filesystem::path & archive_directory, bool remove_dynamic_voxels = false,
    uint64_t min_voxel_points = 1);
  void add(const Keyframe & frame);
  MapData data() const;
  size_t pointCount() const {return voxels_.size();}
  const std::vector<ArchivedKeyframe> & keyframes() const {return keyframes_;}
  const std::filesystem::path & directory() const {return directory_;}

private:
  struct Index
  {
    int64_t x, y, z;
    bool operator==(const Index & other) const {return x == other.x && y == other.y && z == other.z;}
  };
  struct Hash {size_t operator()(const Index & index) const;};
  struct Cell
  {
    Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
    uint64_t count{0};
    uint32_t keyframe_hits{0};
    uint32_t clear_misses{0};
  };
  using Voxels = std::unordered_map<Index, Cell, Hash>;
  std::string frame_;
  double voxel_leaf_;
  size_t max_voxels_;
  bool remove_dynamic_voxels_{false};
  uint64_t min_voxel_points_{1};
  std::filesystem::path directory_;
  Voxels voxels_;
  std::vector<ArchivedKeyframe> keyframes_;
};

// Snapshot directories are immutable: an existing destination is never overwritten.
std::filesystem::path saveSnapshot(const MapData & data, const std::filesystem::path & destination);
MapData loadMap(const std::filesystem::path & path, const std::string & fallback_frame,
  size_t max_points);
}  // namespace my_nav2_mapping
#endif
