#ifndef MY_NAV2_MAPPING__MAP_LOCALIZER_HPP_
#define MY_NAV2_MAPPING__MAP_LOCALIZER_HPP_

#include "my_nav2_mapping/mapping_session.hpp"

namespace my_nav2_mapping
{
struct LocalizationConfig
{
  LoopClosureConfig registration;
  int candidates{3};
  int confirmations{2};
  int max_misses{3};
  double max_update_m{0.8};
  double max_update_rad{0.20};
};

struct LocalizationMatch
{
  Eigen::Isometry3d map_sensor;
  double overlap;
  double rmse;
};

// The archive is immutable. Only the live odometry correction changes.
class MapLocalizer
{
public:
  MapLocalizer(const MapData & map, const LocalizationConfig & config);
  std::optional<LocalizationMatch> update(const Keyframe & frame,
    const std::optional<Eigen::Isometry3d> & initial_map_sensor = std::nullopt);
  void reset();
  const char * status() const;
  const std::optional<Eigen::Isometry3d> & mapFromOdom() const {return correction_;}

private:
  using Pose = Eigen::Isometry3d;
  std::optional<LocalizationMatch> match(const Cloud & scan,
    const std::optional<Pose> & predicted, bool manual) const;
  LocalizationConfig config_;
  LoopClosureDetector index_;
  std::vector<Pose> poses_;
  Cloud::Ptr pcd_;
  std::optional<Pose> correction_, tentative_;
  int confirmations_{0}, misses_{0};
  int64_t last_stamp_{-1};
};
}  // namespace my_nav2_mapping
#endif
