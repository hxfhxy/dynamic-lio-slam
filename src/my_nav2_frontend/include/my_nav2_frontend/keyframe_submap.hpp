#ifndef MY_NAV2_FRONTEND__KEYFRAME_SUBMAP_HPP_
#define MY_NAV2_FRONTEND__KEYFRAME_SUBMAP_HPP_

#include <cstdint>
#include <deque>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace my_nav2_frontend
{

// 只管理已接受的关键帧。pose 和生成的子地图都在第一帧雷达坐标系中。
class KeyframeSubmap
{
public:
  using Cloud = pcl::PointCloud<pcl::PointXYZI>;
  struct Config
  {
    double translation{0.4};
    double rotation{0.25};
    size_t max_keyframes{60};
    size_t max_local_keyframes{10};
    double radius{8.0};
    double voxel_leaf{0.2};
  };
  struct Keyframe
  {
    uint64_t id;
    Cloud::ConstPtr cloud;
    Eigen::Isometry3d pose;
    int64_t stamp_ns;
    bool has_intensity{true};
  };

  explicit KeyframeSubmap(const Config & config);
  bool needsKeyframe(const Eigen::Isometry3d & pose, int64_t stamp_ns) const;
  bool addIfNeeded(
    const Cloud::ConstPtr & cloud, const Eigen::Isometry3d & pose, int64_t stamp_ns,
    bool has_intensity = true);
  Cloud::ConstPtr target(const Eigen::Vector3d & position);
  const std::deque<Keyframe> & keyframes() const {return keyframes_;}
  const std::vector<uint64_t> & selectedIds() const {return selected_ids_;}
  uint64_t revision() const {return revision_;}

private:
  Config config_;
  std::deque<Keyframe> keyframes_;
  uint64_t next_id_{0};
  uint64_t revision_{0};
  bool dirty_{true};
  std::vector<uint64_t> selected_ids_;
  Cloud::ConstPtr target_;
};

}  // namespace my_nav2_frontend
#endif
