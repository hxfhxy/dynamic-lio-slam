#include "my_nav2_frontend/keyframe_submap.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

namespace my_nav2_frontend
{

KeyframeSubmap::KeyframeSubmap(const Config & config)
: config_(config)
{
  if (!std::isfinite(config.translation) || config.translation <= 0.0 ||
    !std::isfinite(config.rotation) || config.rotation <= 0.0 || config.rotation > M_PI ||
    config.max_keyframes < 2 || config.max_local_keyframes == 0 ||
    config.max_local_keyframes > config.max_keyframes ||
    !std::isfinite(config.radius) || config.radius <= 0.0 ||
    !std::isfinite(config.voxel_leaf) || config.voxel_leaf <= 0.0)
  {
    throw std::invalid_argument("Invalid keyframe / local submap parameters");
  }
}

bool KeyframeSubmap::needsKeyframe(const Eigen::Isometry3d & pose, int64_t stamp_ns) const
{
  if (!pose.matrix().allFinite()) {
    return false;
  }
  if (!keyframes_.empty()) {
    if (stamp_ns <= keyframes_.back().stamp_ns) {
      return false;
    }
    const auto delta = keyframes_.back().pose.inverse() * pose;
    if (delta.translation().norm() < config_.translation &&
      Eigen::AngleAxisd(delta.rotation()).angle() < config_.rotation)
    {
      return false;
    }
  }
  return true;
}

bool KeyframeSubmap::addIfNeeded(
  const Cloud::ConstPtr & cloud, const Eigen::Isometry3d & pose, int64_t stamp_ns)
{
  if (!cloud || cloud->empty() || !needsKeyframe(pose, stamp_ns)) {return false;}
  keyframes_.push_back(Keyframe{next_id_++, cloud, pose, stamp_ns});
  while (keyframes_.size() > config_.max_keyframes) {
    keyframes_.pop_front();
  }
  dirty_ = true;
  return true;
}

KeyframeSubmap::Cloud::ConstPtr KeyframeSubmap::target(const Eigen::Vector3d & position)
{
  if (keyframes_.empty()) {
    return std::make_shared<Cloud>();
  }
  std::vector<std::pair<double, const Keyframe *>> nearest;
  nearest.reserve(keyframes_.size());
  for (const auto & frame : keyframes_) {
    nearest.emplace_back((frame.pose.translation() - position).squaredNorm(), &frame);
  }
  std::sort(nearest.begin(), nearest.end(), [](const auto & a, const auto & b) {
      if (a.first != b.first) {return a.first < b.first;}
      return a.second->id > b.second->id;
    });
  std::vector<uint64_t> selected;
  for (const auto & candidate : nearest) {
    if (candidate.first > config_.radius * config_.radius ||
      selected.size() >= config_.max_local_keyframes)
    {
      break;
    }
    selected.push_back(candidate.second->id);
  }
  // 半径内为空时保留最近关键帧，仍然只用历史已接受帧，不把失败帧塞进地图。
  if (selected.empty()) {
    selected.push_back(nearest.front().second->id);
  }
  std::sort(selected.begin(), selected.end());
  if (!dirty_ && selected == selected_ids_) {
    return target_;
  }
  auto merged = std::make_shared<Cloud>();
  for (const auto & frame : keyframes_) {
    if (!std::binary_search(selected.begin(), selected.end(), frame.id)) {continue;}
    Cloud transformed;
    pcl::transformPointCloud(*frame.cloud, transformed, frame.pose.matrix().cast<float>());
    *merged += transformed;
  }
  auto filtered = std::make_shared<Cloud>();
  pcl::VoxelGrid<pcl::PointXYZ> voxel;
  voxel.setInputCloud(merged);
  voxel.setLeafSize(config_.voxel_leaf, config_.voxel_leaf, config_.voxel_leaf);
  voxel.filter(*filtered);
  target_ = filtered;
  selected_ids_ = std::move(selected);
  dirty_ = false;
  ++revision_;
  return target_;
}

}  // namespace my_nav2_frontend
