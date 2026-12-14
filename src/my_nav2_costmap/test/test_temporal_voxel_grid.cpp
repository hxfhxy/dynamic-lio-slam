#include "my_nav2_costmap/temporal_voxel_grid.hpp"

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using my_nav2_costmap::TemporalVoxelGrid;

std::vector<Eigen::Vector3d> cylinderPoints(double cx, double cy, double radius, double z_min, double z_max)
{
  std::vector<Eigen::Vector3d> pts;
  for (int i = 0; i < 36; ++i) {
    const double a = 2.0 * M_PI * static_cast<double>(i) / 36.0;
    for (double z = z_min; z <= z_max + 1e-6; z += 0.08) {
      pts.emplace_back(cx + radius * std::cos(a), cy + radius * std::sin(a), z);
    }
  }
  return pts;
}

}  // namespace

TEST(TemporalVoxelGridTest, ClearsMovingPedestrianTrailEvenUnderOpenSkyRays)
{
  TemporalVoxelGrid::Config cfg;
  cfg.free_decay_time = 0.20;
  cfg.free_clear_hits = 2;
  cfg.occluded_decay_time = 0.0;
  TemporalVoxelGrid grid(cfg);

  // Sensor at z = 0.25m looking horizontally in an open-sky roofless bookstore.
  Eigen::Isometry3d world_from_sensor = Eigen::Isometry3d::Identity();
  world_from_sensor.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);

  // t=0.0s: Pedestrian stands at x=1.8m, y=0.0m (points inside +-15 deg vertical FOV: sensor z in [0.05, 0.40]).
  auto scan0 = cylinderPoints(1.8, 0.0, 0.20, 0.05, 0.40);
  const auto dirty0 = grid.integrateScan(0.0, world_from_sensor, scan0);
  EXPECT_TRUE(dirty0.dirty);
  ASSERT_GT(grid.voxelCount(), 10u);

  // t=0.1s..0.4s: Pedestrian walks away to y=1.5m. No ceiling/wall behind x=1.8, y=0.0 (open sky -> omitted points)!
  // The old position (1.8, 0.0) MUST be completely cleared by open-sky visibility!
  for (int step = 1; step <= 4; ++step) {
    auto scan = cylinderPoints(1.8, 1.5, 0.20, 0.05, 0.40);
    grid.integrateScan(0.1 * step, world_from_sensor, scan);
  }

  for (const auto & entry : grid.columns()) {
    const double wy = (static_cast<double>(entry.first.y) + 0.5) * cfg.xy_resolution;
    EXPECT_GT(wy, 1.0) << "Stale pedestrian trail voxel remained at y=" << wy;
  }
  EXPECT_GT(grid.columnCount(), 5u);
}

TEST(TemporalVoxelGridTest, PreservesStaticTabletopWhenLowerBeamPassesUnderneath)
{
  TemporalVoxelGrid::Config cfg;
  cfg.free_decay_time = 0.20;
  cfg.free_clear_hits = 2;
  cfg.occluded_decay_time = 0.0;
  TemporalVoxelGrid grid(cfg);

  Eigen::Isometry3d world_from_sensor = Eigen::Isometry3d::Identity();
  world_from_sensor.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);

  // Table at x=2.2m, y in [-0.3, 0.3], tabletop at world z=0.75m (sensor z=0.50m, el=+12.8 deg),
  // PLUS horizontal 0-deg beam passing UNDER the table to a back wall at x=5.0m (sensor z=0.0m)!
  auto build_table_scan = []() {
      std::vector<Eigen::Vector3d> pts;
      for (double y = -0.3; y <= 0.301; y += 0.03) {
        pts.emplace_back(2.2, y, 0.50);   // tabletop at world z=0.75m
        pts.emplace_back(5.0, y, 0.00);   // beam passing under table hitting back wall at world z=0.25m
      }
      return pts;
    };

  for (int step = 0; step < 10; ++step) {
    grid.integrateScan(0.1 * step, world_from_sensor, build_table_scan());
  }

  // Tabletop voxels must remain 100% solid without flickering or being erased by the lower beam!
  int table_cols = 0;
  for (const auto & entry : grid.columns()) {
    const double wx = (static_cast<double>(entry.first.x) + 0.5) * cfg.xy_resolution;
    if (std::abs(wx - 2.2) < 0.15) {
      ++table_cols;
    }
  }
  EXPECT_GE(table_cols, 10);
}

TEST(TemporalVoxelGridTest, PreservesOccludedStaticObstacleBehindCloserPedestrian)
{
  TemporalVoxelGrid::Config cfg;
  cfg.free_decay_time = 0.20;
  cfg.free_clear_hits = 2;
  cfg.occluded_decay_time = 0.0;  // global_costmap semantics: remember occluded static obstacles
  TemporalVoxelGrid grid(cfg);

  Eigen::Isometry3d world_from_sensor = Eigen::Isometry3d::Identity();
  world_from_sensor.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);

  // First observe a static shelf at x=2.8m, y=0.0m, world z=0.65m (sensor z=0.40m).
  std::vector<Eigen::Vector3d> shelf_scan;
  for (double y = -0.2; y <= 0.201; y += 0.04) {
    shelf_scan.emplace_back(2.8, y, 0.40);
  }
  grid.integrateScan(0.0, world_from_sensor, shelf_scan);
  const size_t initial_voxels = grid.voxelCount();
  ASSERT_GT(initial_voxels, 4u);

  // Then a pedestrian walks in front of the shelf at x=1.2m (occluding it for 0.5s).
  std::vector<Eigen::Vector3d> occluded_scan;
  for (double y = -0.4; y <= 0.401; y += 0.02) {
    for (double z = 0.0; z <= 0.65; z += 0.05) {
      occluded_scan.emplace_back(1.2, y, z);
    }
  }
  for (int step = 1; step <= 5; ++step) {
    grid.integrateScan(0.1 * step, world_from_sensor, occluded_scan);
  }

  // Shelf voxels at x=2.8m MUST still be preserved because they were occluded, not seen through!
  int shelf_cols = 0;
  for (const auto & entry : grid.columns()) {
    const double wx = (static_cast<double>(entry.first.x) + 0.5) * cfg.xy_resolution;
    if (std::abs(wx - 2.8) < 0.15) {
      ++shelf_cols;
    }
  }
  EXPECT_GE(shelf_cols, 5);
}

TEST(TemporalVoxelGridTest, ClearsTopRingBoundaryVoxelWithoutCenterRoundingFalseMiss)
{
  TemporalVoxelGrid::Config cfg;
  cfg.free_decay_time = 0.15;
  cfg.free_clear_hits = 2;
  cfg.occluded_decay_time = 0.0;
  TemporalVoxelGrid grid(cfg);

  Eigen::Isometry3d world_from_sensor = Eigen::Isometry3d::Identity();
  world_from_sensor.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);

  // At d=1.0m, +15 deg ring hits sensor z=0.268m -> world z=0.518m (voxel center would round up to 0.55m -> +16.7 deg!).
  // Using exact hit point projection must keep it inside the +15 deg FOV and clear it immediately when ped leaves!
  std::vector<Eigen::Vector3d> scan0{{1.0, 0.0, 0.2679}};
  grid.integrateScan(0.0, world_from_sensor, scan0);
  ASSERT_EQ(grid.voxelCount(), 1u);

  std::vector<Eigen::Vector3d> empty_scan;
  grid.integrateScan(0.1, world_from_sensor, empty_scan);
  grid.integrateScan(0.2, world_from_sensor, empty_scan);
  EXPECT_EQ(grid.voxelCount(), 0u);
}
