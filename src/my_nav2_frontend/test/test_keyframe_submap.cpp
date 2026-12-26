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
  pcl::PointXYZI pt;
  pt.x = 1.0f;
  pt.y = 0.0f;
  pt.z = 0.5f;
  pt.intensity = 10.0f;
  points->push_back(pt);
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

TEST(KeyframeSubmap, MissingIntensityKeyframeDoesNotCorruptValidSubmapTexture)
{
  Submap submap(Submap::Config{});
  auto kf0 = std::make_shared<Submap::Cloud>();
  pcl::PointXYZI p0;
  p0.x = 1.0f; p0.y = 0.0f; p0.z = 0.5f; p0.intensity = 1.5f;
  kf0->push_back(p0);

  auto kf1 = std::make_shared<Submap::Cloud>();
  pcl::PointXYZI p1a, p1b;
  p1a.x = 0.0f; p1a.y = 0.0f; p1a.z = 0.5f; p1a.intensity = 0.0f;
  p1b.x = 2.0f; p1b.y = 0.0f; p1b.z = 0.5f; p1b.intensity = 0.0f;
  kf1->push_back(p1a);
  kf1->push_back(p1b);

  ASSERT_TRUE(submap.addIfNeeded(kf0, pose(0.0), 1, true));
  ASSERT_TRUE(submap.addIfNeeded(kf1, pose(1.0), 2, false));
  const auto target = submap.target(Eigen::Vector3d::Zero());
  ASSERT_EQ(target->size(), 2u);
  bool found_shared = false;
  bool found_only_missing = false;
  for (const auto & pt : *target) {
    if (std::abs(pt.x - 1.0f) < 1e-4f) {
      found_shared = true;
      EXPECT_NEAR(pt.intensity, 1.5f, 1e-5f);
    } else if (std::abs(pt.x - 3.0f) < 1e-4f) {
      found_only_missing = true;
      EXPECT_TRUE(std::isnan(pt.intensity));
    }
  }
  EXPECT_TRUE(found_shared);
  EXPECT_TRUE(found_only_missing);
}

TEST(KeyframeSubmap, PerPointNanIntensityDoesNotPoisonValidVoxelNeighbors)
{
  Submap submap(Submap::Config{});
  auto kf = std::make_shared<Submap::Cloud>();
  pcl::PointXYZI p_valid, p_nan_shared, p_nan_alone;
  p_valid.x = 1.01f; p_valid.y = 0.01f; p_valid.z = 0.50f; p_valid.intensity = 1.8f;
  p_nan_shared.x = 1.05f; p_nan_shared.y = 0.02f; p_nan_shared.z = 0.50f;
  p_nan_shared.intensity = std::numeric_limits<float>::quiet_NaN();
  p_nan_alone.x = 3.00f; p_nan_alone.y = 0.00f; p_nan_alone.z = 0.50f;
  p_nan_alone.intensity = std::numeric_limits<float>::quiet_NaN();
  kf->push_back(p_valid);
  kf->push_back(p_nan_shared);
  kf->push_back(p_nan_alone);

  ASSERT_TRUE(submap.addIfNeeded(kf, pose(0.0), 1, true));
  const auto target = submap.target(Eigen::Vector3d::Zero());
  ASSERT_EQ(target->size(), 2u);
  bool found_shared = false;
  bool found_alone = false;
  for (const auto & pt : *target) {
    if (std::abs(pt.x - 1.03f) < 1e-3f) {
      found_shared = true;
      EXPECT_NEAR(pt.intensity, 1.8f, 1e-5f);
    } else if (std::abs(pt.x - 3.00f) < 1e-3f) {
      found_alone = true;
      EXPECT_TRUE(std::isnan(pt.intensity));
    }
  }
  EXPECT_TRUE(found_shared);
  EXPECT_TRUE(found_alone);
}
