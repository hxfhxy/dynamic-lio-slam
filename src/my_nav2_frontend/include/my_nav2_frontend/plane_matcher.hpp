#pragma once

#include <memory>
#include "my_nav2_frontend/keyframe_submap.hpp"
#include "my_nav2_frontend/lio_filter.hpp"

namespace my_nav2_frontend
{

// Lambertian log1p + 27-neighbor Gaussian high-pass intensity filter.
// Removes multiplicative range/incidence falloff and tames specular glints;
// returns false and zeroes output when the cloud carries no varying intensity.
bool applySmoothHighPassIntensity(KeyframeSubmap::Cloud & cloud, double cell_size = 0.75);

// The spatial index is shared across scans while the keyframe selection is unchanged.
class PlaneMatcher
{
public:
  using Cloud = KeyframeSubmap::Cloud;
  explicit PlaneMatcher(const LioConfig & config) : config_(config) {}
  bool correct(LioFilter & filter, const Cloud & source, const Cloud::ConstPtr & target,
    const Pose & imu_lidar, bool source_has_intensity = true);

private:
  struct Index;
  std::shared_ptr<Index> index_;
  LioConfig config_;
};

}  // namespace my_nav2_frontend
