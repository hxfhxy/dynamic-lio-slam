#pragma once

#include <memory>
#include "my_nav2_frontend/keyframe_submap.hpp"
#include "my_nav2_frontend/lio_filter.hpp"

namespace my_nav2_frontend
{

// The spatial index is shared across scans while the keyframe selection is unchanged.
class PlaneMatcher
{
public:
  using Cloud = KeyframeSubmap::Cloud;
  explicit PlaneMatcher(const LioConfig & config) : config_(config) {}
  bool correct(LioFilter & filter, const Cloud & source, const Cloud::ConstPtr & target,
    const Pose & imu_lidar);

private:
  struct Index;
  std::shared_ptr<Index> index_;
  LioConfig config_;
};

}  // namespace my_nav2_frontend
