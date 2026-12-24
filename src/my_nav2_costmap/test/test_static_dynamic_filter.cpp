#include "my_nav2_costmap/static_dynamic_filter.hpp"

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using my_nav2_costmap::StaticDynamicFilter;

void addWall(
  std::vector<Eigen::Vector3d> & pts, double x, double y_lo, double y_hi, double z_lo, double z_hi)
{
  for (double y = y_lo; y <= y_hi + 1e-6; y += 0.08) {
    for (double z = z_lo; z <= z_hi + 1e-6; z += 0.10) {
      pts.emplace_back(x, y, z);
    }
  }
}

void addPedestrian(std::vector<Eigen::Vector3d> & pts, double cx, double cy)
{
  for (int i = 0; i < 24; ++i) {
    const double a = 2.0 * M_PI * static_cast<double>(i) / 24.0;
    // Include low base ring (sensor z = -0.18 -> world z = 0.07) up to torso (sensor z = 0.65 -> world z = 0.90)
    for (double z = -0.18; z <= 0.66; z += 0.08) {
      pts.emplace_back(cx + 0.20 * std::cos(a), cy + 0.20 * std::sin(a), z);
    }
  }
}

}  // namespace

TEST(StaticDynamicFilterTest, SeparatesMovingPedestrianFromStaticWallAndPreservesAnkleMask)
{
  StaticDynamicFilter::Config cfg;
  cfg.ray_stride = 1;
  StaticDynamicFilter filter(cfg);

  Eigen::Isometry3d odom_from_sensor = Eigen::Isometry3d::Identity();
  odom_from_sensor.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);

  // First 6 frames: empty corridor with static back wall at x=4.5m -> corridor x in [0.5, 4.0] becomes ever-free!
  for (int k = 0; k < 6; ++k) {
    std::vector<Eigen::Vector3d> scan;
    addWall(scan, 4.5, -2.0, 2.0, -0.10, 0.90);
    const auto res = filter.processScan(0.1 * k, odom_from_sensor, scan);
    EXPECT_TRUE(res.dynamic_clusters.empty());
  }

  // Frame 6: Pedestrian steps into the known-free corridor at (2.0, 0.0)!
  std::vector<Eigen::Vector3d> scan_with_ped;
  addWall(scan_with_ped, 4.5, -2.0, 2.0, -0.10, 0.90);
  const size_t wall_count = scan_with_ped.size();
  addPedestrian(scan_with_ped, 2.0, 0.0);

  const auto res = filter.processScan(0.6, odom_from_sensor, scan_with_ped);
  ASSERT_EQ(res.dynamic_clusters.size(), 1u);
  EXPECT_NEAR(res.dynamic_clusters.front().cx, 2.0, 0.15);
  EXPECT_NEAR(res.dynamic_clusters.front().cy, 0.0, 0.15);

  // Static wall points MUST NOT be marked dynamic!
  int wall_false_pos = 0;
  for (size_t i = 0; i < wall_count; ++i) {
    wall_false_pos += res.is_dynamic[i];
  }
  EXPECT_EQ(wall_false_pos, 0);

  // Pedestrian points (INCLUDING the low base ring at world z=0.07m!) MUST be marked dynamic!
  int ped_detected = 0;
  for (size_t i = wall_count; i < scan_with_ped.size(); ++i) {
    ped_detected += res.is_dynamic[i];
  }
  EXPECT_EQ(ped_detected, static_cast<int>(scan_with_ped.size() - wall_count));
}

TEST(StaticDynamicFilterTest, DetectsMovingPedestrianViaVelocityTrackerEvenWithoutPriorFreeSpace)
{
  StaticDynamicFilter::Config cfg;
  cfg.ray_stride = 1;
  StaticDynamicFilter filter(cfg);

  Eigen::Isometry3d odom_from_sensor = Eigen::Isometry3d::Identity();
  odom_from_sensor.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);

  // Pedestrian is ALREADY present from frame 0 and walks radially toward the robot from x=3.2m -> 2.4m!
  // Also place a static tabletop at (2.5, 1.5, world z=0.75m) that NEVER moves.
  my_nav2_costmap::FilterResult last_res;
  size_t static_end = 0;
  for (int k = 0; k <= 8; ++k) {
    std::vector<Eigen::Vector3d> scan;
    // Static table at (2.5, 1.5), world z=0.75m (sensor z=0.50m)
    for (double x = 2.2; x <= 2.8; x += 0.08) {
      for (double y = 1.2; y <= 1.8; y += 0.08) {
        scan.emplace_back(x, y, 0.50);
      }
    }
    static_end = scan.size();
    addPedestrian(scan, 3.2 - 0.10 * k, 0.0);
    last_res = filter.processScan(0.1 * k, odom_from_sensor, scan);
  }

  ASSERT_EQ(last_res.dynamic_clusters.size(), 1u);
  EXPECT_NEAR(last_res.dynamic_clusters.front().cx, 2.4, 0.15);
  EXPECT_LT(last_res.dynamic_clusters.front().vx, -0.3);

  // Static table must stay 100% static!
  int table_false_pos = 0;
  for (size_t i = 0; i < static_end; ++i) {
    table_false_pos += last_res.is_dynamic[i];
  }
  EXPECT_EQ(table_false_pos, 0);
}

TEST(StaticDynamicFilterTest, NeverFalseFlagsStaticChairOrTableUnderGrazingRays)
{
  StaticDynamicFilter::Config cfg;
  cfg.ray_stride = 1;
  StaticDynamicFilter filter(cfg);

  Eigen::Isometry3d odom_from_sensor = Eigen::Isometry3d::Identity();
  odom_from_sensor.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);

  // Small static stool/chair at x=2.5m, y=0.0m, height world z in [0.35, 0.65] (sensor z in [0.10, 0.40]),
  // WITH rays passing right underneath (sensor z=0.0m) AND grazing 5cm past both left & right sides to a back wall at x=5.0m!
  for (int k = 0; k < 15; ++k) {
    std::vector<Eigen::Vector3d> scan;
    // Chair seat + legs
    for (double x = 2.35; x <= 2.65; x += 0.06) {
      for (double y = -0.18; y <= 0.18; y += 0.06) {
        scan.emplace_back(x, y, 0.15);
        scan.emplace_back(x, y, 0.25);
        scan.emplace_back(x, y, 0.35);
      }
    }
    // Grazing rays right underneath and right alongside the chair hitting wall at x=5.0m
    for (double y = -1.0; y <= 1.0; y += 0.05) {
      scan.emplace_back(5.0, y, 0.00);
      if (std::abs(y) > 0.20) {
        scan.emplace_back(5.0, y, 0.15);
        scan.emplace_back(5.0, y, 0.25);
        scan.emplace_back(5.0, y, 0.35);
      }
    }
    const auto res = filter.processScan(0.1 * k, odom_from_sensor, scan);
    EXPECT_TRUE(res.dynamic_clusters.empty()) << "False positive on static chair at frame " << k;
  }
}

TEST(StaticDynamicFilterTest, NeverFalseFlagsParallaxSlidingWallBehindForegroundOccluder)
{
  StaticDynamicFilter::Config cfg;
  cfg.ray_stride = 1;
  StaticDynamicFilter filter(cfg);

  // Robot drives along y = -0.5 -> +0.5 past a foreground bookshelf occluder,
  // exposing a sliding 0.35m slit on a static background wall at x = 3.2m (y slides from -1.0 -> +0.2).
  // The foreground occluder blocks the previously seen wall portion, so ray_r < r_start -> MUST NOT trigger!
  for (int k = 0; k < 12; ++k) {
    Eigen::Isometry3d odom_from_sensor = Eigen::Isometry3d::Identity();
    odom_from_sensor.translation() = Eigen::Vector3d(0.0, -0.5 + 0.08 * k, 0.25);

    std::vector<Eigen::Vector3d> scan;
    const double slit_center_world_y = -1.0 + 0.10 * k;
    const double sensor_y = odom_from_sensor.translation().y();
    // Exposed static wall slit at world x = 3.2m, y in [slit_center - 0.15, slit_center + 0.15]
    addWall(
      scan, 3.2, slit_center_world_y - sensor_y - 0.15, slit_center_world_y - sensor_y + 0.15,
      0.0, 0.70);
    // Foreground occluder wall at world x = 1.6m blocking everything south of slit_center - 0.15
    addWall(scan, 1.6, -2.5 - sensor_y, slit_center_world_y - sensor_y - 0.18, 0.0, 0.70);

    const auto res = filter.processScan(0.1 * k, odom_from_sensor, scan);
    EXPECT_TRUE(res.dynamic_clusters.empty()) << "False positive on parallax wall slit at frame " << k;
  }
}

TEST(StaticDynamicFilterTest, DemotesStationaryObjectBackToStaticAfterLockout)
{
  StaticDynamicFilter::Config cfg;
  cfg.ray_stride = 1;
  StaticDynamicFilter filter(cfg);

  Eigen::Isometry3d odom_from_sensor = Eigen::Isometry3d::Identity();
  odom_from_sensor.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);

  // Build ever-free corridor first
  for (int k = 0; k < 6; ++k) {
    std::vector<Eigen::Vector3d> scan;
    addWall(scan, 4.5, -2.0, 2.0, -0.10, 0.90);
    filter.processScan(0.1 * k, odom_from_sensor, scan);
  }

  // Place a stationary box/pedestrian at (2.0, 0.0) that NEVER moves for 1.2s (12 frames)
  my_nav2_costmap::FilterResult last_res;
  for (int k = 0; k < 12; ++k) {
    std::vector<Eigen::Vector3d> scan;
    addWall(scan, 4.5, -2.0, 2.0, -0.10, 0.90);
    addPedestrian(scan, 2.0, 0.0);
    last_res = filter.processScan(0.6 + 0.1 * k, odom_from_sensor, scan);
    if (k == 0) {
      // Immediately detected on arrival in ever-free space
      EXPECT_EQ(last_res.dynamic_clusters.size(), 1u);
    }
  }
  // After > 0.65s of zero displacement, it must be demoted back to static (zero feedback loop!)
  EXPECT_TRUE(last_res.dynamic_clusters.empty());
}

TEST(StaticDynamicFilterTest, NeverFalseFlagsFloatingOverhangingTabletop)
{
  StaticDynamicFilter::Config cfg;
  cfg.ray_stride = 1;
  StaticDynamicFilter filter(cfg);

  // Robot drives near an overhanging display desk (world z in [0.95, 1.15]) with open air underneath;
  // its +15 deg FOV slices a sliding edge along y = -1.0 -> +0.2 while horizontal rays pass under the desk!
  for (int k = 0; k < 12; ++k) {
    Eigen::Isometry3d odom_from_sensor = Eigen::Isometry3d::Identity();
    odom_from_sensor.translation() = Eigen::Vector3d(0.0, -0.5 + 0.08 * k, 0.25);

    std::vector<Eigen::Vector3d> scan;
    const double sensor_y = odom_from_sensor.translation().y();
    const double edge_y = -1.0 + 0.10 * k;
    // Floating desk edge at world x = 1.8m, world z in [0.95, 1.15] (sensor z in [0.70, 0.90])
    addWall(scan, 1.8, edge_y - sensor_y - 0.12, edge_y - sensor_y + 0.12, 0.70, 0.90);
    // Horizontal rays passing under the desk to back wall at world x = 4.5m
    addWall(scan, 4.5, -2.5 - sensor_y, 2.5 - sensor_y, -0.05, 0.35);

    const auto res = filter.processScan(0.1 * k, odom_from_sensor, scan);
    EXPECT_TRUE(res.dynamic_clusters.empty()) << "False positive on overhanging tabletop at frame " << k;
  }
}

TEST(StaticDynamicFilterTest, DetectsPedestrianOnElevatedFloorIn6DoF)
{
  StaticDynamicFilter::Config cfg;
  cfg.ray_stride = 1;
  StaticDynamicFilter filter(cfg);

  // Robot climbed onto an upper floor (base_footprint z = 1.50 m, sensor 0.90 m above base)
  Eigen::Isometry3d base_from_sensor = Eigen::Isometry3d::Identity();
  base_from_sensor.translation() = Eigen::Vector3d(0.27, 0.0, 0.90);
  Eigen::Isometry3d odom_from_base = Eigen::Isometry3d::Identity();
  odom_from_base.translation() = Eigen::Vector3d(0.0, 0.0, 1.50);
  const Eigen::Isometry3d odom_from_sensor = odom_from_base * base_from_sensor;

  // Build ever-free corridor at elevated floor height (sensor z in [-0.70, +0.40] => rel_z in [0.20, 1.30])
  for (int k = 0; k < 6; ++k) {
    std::vector<Eigen::Vector3d> scan;
    addWall(scan, 4.5, -2.0, 2.0, -0.70, 0.40);
    const auto res = filter.processScan(0.1 * k, odom_from_sensor, scan, &base_from_sensor);
    EXPECT_TRUE(res.dynamic_clusters.empty());
  }

  // Pedestrian steps into elevated corridor at x=2.0m, y=0.0m (feet at sensor z=-0.80 => rel_z=0.10, torso up to rel_z=1.20)
  std::vector<Eigen::Vector3d> scan_with_ped;
  addWall(scan_with_ped, 4.5, -2.0, 2.0, -0.70, 0.40);
  for (int i = 0; i < 24; ++i) {
    const double a = 2.0 * M_PI * static_cast<double>(i) / 24.0;
    for (double z = -0.80; z <= 0.30; z += 0.10) {
      scan_with_ped.emplace_back(2.0 + 0.20 * std::cos(a), 0.20 * std::sin(a), z);
    }
  }
  const auto res = filter.processScan(0.6, odom_from_sensor, scan_with_ped, &base_from_sensor);
  ASSERT_EQ(res.dynamic_clusters.size(), 1u);
  EXPECT_NEAR(res.dynamic_clusters.front().cx, 2.27, 0.20);
}

TEST(StaticDynamicFilterTest, DuplicateBeamsCountOnceInDenseAndSparseWindows)
{
  // Both windows cover the wall. The second exceeds the local mask budget.
  for (double range : {5.0, 1000.0}) {
    StaticDynamicFilter::Config cfg;
    cfg.free_ray_max_range = range;
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(-10.08, -3.6, 0.25);
    std::vector<Eigen::Vector3d> wall;
    addWall(wall, 4.5, -2.0, 2.0, -0.10, 0.90);
    const auto original = wall;
    for (int repeat = 0; repeat < 6; ++repeat) {
      wall.insert(wall.end(), original.begin(), original.end());
    }
    auto walk_in = wall;
    addPedestrian(walk_in, 2.0, 0.0);
    for (int frames : {1, cfg.min_free_count}) {
      StaticDynamicFilter filter(cfg);
      for (int i = 0; i < frames; ++i) {
        filter.processScan(i * 0.1, pose, wall);
      }
      const auto result = filter.processScan(frames * 0.1, pose, walk_in);
      EXPECT_EQ(result.dynamic_clusters.size(), frames == 1 ? 0u : 1u);
    }
  }
}
