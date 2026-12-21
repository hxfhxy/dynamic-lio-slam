#pragma once

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace dynamic_voxel_mapping
{
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

enum class ClearingMode
{
  Disabled,
  FiniteReturns,       // Historical finite-return baseline.
  LegacyOpenSky,       // Historical empty-bin baseline.
  AdaptiveFiniteReturns  // Recheck persistent and near-ground voxels with exact rays.
};

struct Options
{
  double voxel_leaf{0.10};
  size_t max_voxels{2000000};
  ClearingMode clearing{ClearingMode::AdaptiveFiniteReturns};
};

// Incremental voxel map. Each instance uses a fixed configuration. Supply
// observations in chronological order, expressed in the sensor frame.
class VoxelMap
{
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

public:
  // Preflight the incoming frame before doing any external archival I/O.
  // The prepared frame must be consumed with the same scan and pose.
  class PreparedScan
  {
  public:
    PreparedScan() = default;

  private:
    friend class VoxelMap;
    const VoxelMap * owner{nullptr};
    size_t scan_count{0};
    Voxels cells;
  };

  explicit VoxelMap(Options options = {});
  VoxelMap(VoxelMap &&) = default;
  VoxelMap & operator=(VoxelMap &&) = default;
  VoxelMap(const VoxelMap &) = delete;
  VoxelMap & operator=(const VoxelMap &) = delete;
  const Options & options() const {return options_;}
  size_t size() const {return voxels.size();}
  size_t scanCount() const {return count;}
  PreparedScan prepare(const Cloud & cloud, const Eigen::Isometry3d & pose) const;
  void integrate(const Cloud & cloud, const Eigen::Isometry3d & pose, const PreparedScan & prepared);
  void addScan(const Cloud & cloud, const Eigen::Isometry3d & pose);
  Cloud::Ptr centroids(uint64_t min_points = 1) const;

private:
  Options options_;
  Voxels voxels;
  // References to entries survive unordered_map rehashing. Remove the
  // candidate reference before proceeding to another tile.
  std::unordered_map<Index, std::vector<Voxels::value_type *>, Hash> candidates;
  size_t count{0};
};
}  // namespace dynamic_voxel_mapping
