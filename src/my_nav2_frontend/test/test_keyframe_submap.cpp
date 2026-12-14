#include "my_nav2_frontend/keyframe_submap.hpp"

#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

using Submap = my_nav2_frontend::KeyframeSubmap;

namespace
{
Eigen::Isometry3d pose(double x, double yaw = 0.0)
{
  auto value = Eigen::Isometry3d::Identity();
  value.translation().x() = x;
  value.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return value;
}

Submap::Cloud::ConstPtr cloud()
{
  auto points = std::make_shared<Submap::Cloud>();
  points->push_back(pcl::PointXYZ(1.0f, 0.0f, 0.5f));
  return points;
}
}  // namespace

TEST(KeyframeSubmap, ThresholdUsesLastKeyframeAndAllowsPureRotation)
{
  Submap submap(Submap::Config{});
  ASSERT_TRUE(submap.addIfNeeded(cloud(), pose(0.0), 1));
  EXPECT_FALSE(submap.addIfNeeded(cloud(), pose(0.2), 2));
  EXPECT_FALSE(submap.addIfNeeded(cloud(), pose(0.3), 3));
  EXPECT_TRUE(submap.addIfNeeded(cloud(), pose(0.41), 4));
  EXPECT_FALSE(submap.addIfNeeded(cloud(), pose(0.41, 0.2), 5));
  EXPECT_TRUE(submap.addIfNeeded(cloud(), pose(0.41, 0.26), 6));
  EXPECT_EQ(submap.keyframes().size(), 3u);
}

TEST(KeyframeSubmap, MergesInFixedFrameAndCachesUnchangedTarget)
{
  Submap submap(Submap::Config{});
  submap.addIfNeeded(cloud(), pose(0.0), 1);
  submap.addIfNeeded(cloud(), pose(2.0, M_PI / 2.0), 2);
  const auto target = submap.target(Eigen::Vector3d::Zero());
  ASSERT_EQ(target->size(), 2u);
  bool first = false, second = false;
  for (const auto & point : *target) {
    first |= std::abs(point.x - 1.0) < 1e-5 && std::abs(point.y) < 1e-5;
    second |= std::abs(point.x - 2.0) < 1e-5 && std::abs(point.y - 1.0) < 1e-5;
    EXPECT_NEAR(point.z, 0.5, 1e-5);
  }
  EXPECT_TRUE(first);
  EXPECT_TRUE(second);
  const auto revision = submap.revision();
  EXPECT_EQ(submap.target(Eigen::Vector3d(0.1, 0, 0)), target);
  EXPECT_EQ(submap.revision(), revision);
}

TEST(KeyframeSubmap, SelectsNearbyKeyframesAndFallsBackToNearest)
{
  Submap::Config config;
  config.max_local_keyframes = 2;
  config.radius = 1.1;
  Submap submap(config);
  for (int i = 0; i < 5; ++i) {
    submap.addIfNeeded(cloud(), pose(i), i + 1);
  }
  submap.target(Eigen::Vector3d(2.1, 0, 0));
  EXPECT_EQ(submap.selectedIds(), (std::vector<uint64_t>{2, 3}));
  const auto revision = submap.revision();
  submap.target(Eigen::Vector3d(100, 0, 0));
  EXPECT_EQ(submap.selectedIds(), (std::vector<uint64_t>{4}));
  EXPECT_GT(submap.revision(), revision);
}

TEST(KeyframeSubmap, EvictsOldHistoryAndVoxelFiltersDuplicates)
{
  Submap::Config config;
  config.max_keyframes = 3;
  config.max_local_keyframes = 2;
  Submap submap(config);
  for (int i = 0; i < 10; ++i) {
    submap.addIfNeeded(cloud(), pose(i), i + 1);
    submap.target(Eigen::Vector3d(i, 0, 0));
    EXPECT_LE(submap.keyframes().size(), 3u);
    EXPECT_LE(submap.selectedIds().size(), 2u);
  }
  EXPECT_EQ(submap.keyframes().front().id, 7u);
  EXPECT_EQ(submap.selectedIds(), (std::vector<uint64_t>{8, 9}));
  Submap duplicates(Submap::Config{});
  duplicates.addIfNeeded(cloud(), pose(0), 1);
  duplicates.addIfNeeded(cloud(), pose(1), 2);
  duplicates.addIfNeeded(cloud(), pose(0), 3);
  EXPECT_EQ(duplicates.target(Eigen::Vector3d::Zero())->size(), 2u);
}

TEST(KeyframeSubmap, InvalidFramesAndParametersDoNotChangeHistory)
{
  Submap submap(Submap::Config{});
  EXPECT_TRUE(submap.target(Eigen::Vector3d::Zero())->empty());
  submap.addIfNeeded(cloud(), pose(0), 10);
  const auto target = submap.target(Eigen::Vector3d::Zero());
  const auto revision = submap.revision();
  EXPECT_FALSE(submap.addIfNeeded(cloud(), pose(1), 9));
  EXPECT_FALSE(submap.addIfNeeded({}, pose(1), 11));
  EXPECT_FALSE(submap.addIfNeeded(std::make_shared<Submap::Cloud>(), pose(1), 11));
  auto invalid_pose = pose(1);
  invalid_pose.translation().x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(submap.addIfNeeded(cloud(), invalid_pose, 11));
  EXPECT_EQ(submap.keyframes().size(), 1u);
  EXPECT_EQ(submap.target(Eigen::Vector3d::Zero()), target);
  EXPECT_EQ(submap.revision(), revision);
  Submap::Config config;
  config.max_local_keyframes = config.max_keyframes + 1;
  EXPECT_THROW(Submap invalid(config), std::invalid_argument);
  config = Submap::Config{};
  config.voxel_leaf = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(Submap invalid(config), std::invalid_argument);
}
