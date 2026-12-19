#include "my_nav2_mapping/mapping_session.hpp"
#include <cstdlib>
#include <fstream>
#include <limits>
#include <gtest/gtest.h>

namespace fs = std::filesystem;
using namespace my_nav2_mapping;

class MappingTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char pattern[] = "/tmp/nav2_mapping_unit_XXXXXX";
    directory = ::mkdtemp(pattern);
  }
  void TearDown() override {fs::remove_all(directory);}
  Keyframe frame(uint64_t id, double x = 0)
  {
    Keyframe result;
    result.id = id;
    result.stamp_ns = static_cast<int64_t>(id + 1) * 100000000;
    result.sensor_frame = "laser";
    result.pose.translation().x() = x;
    auto cloud = std::make_shared<Cloud>();
    cloud->push_back(pcl::PointXYZ(0.01f, 0.02f, 0.03f));
    cloud->push_back(pcl::PointXYZ(0.03f, 0.02f, 0.03f));
    result.cloud = cloud;
    return result;
  }
  fs::path directory;
};

TEST_F(MappingTest, KeepsFullThreeDimensionalPoseAndVoxelCentroids)
{
  MappingSession session("odom", .1, 1000, directory / "live");
  auto first = frame(0);
  first.pose.translation() = Eigen::Vector3d(1, 2, 3);
  first.pose.linear() = Eigen::AngleAxisd(M_PI/2, Eigen::Vector3d::UnitX()).toRotationMatrix();
  session.add(first);
  const auto data = session.data();
  ASSERT_EQ(data.cloud->size(), 1u);
  EXPECT_NEAR(data.cloud->front().x, 1.02, 1e-5);
  EXPECT_NEAR(data.cloud->front().y, 1.97, 1e-5);
  EXPECT_NEAR(data.cloud->front().z, 3.02, 1e-5);
  EXPECT_TRUE(fs::exists(session.keyframes()[0].directory / "pose.yaml"));
  EXPECT_TRUE(fs::exists(session.keyframes()[0].directory / "cloud.pcd"));
}

TEST_F(MappingTest, RepeatedObservationsAreSpatiallyBoundedAndOldFramesStayOnDisk)
{
  MappingSession session("odom", .1, 1000, directory / "live");
  for (int i = 0; i < 70; ++i) {session.add(frame(i));}
  EXPECT_EQ(session.pointCount(), 1u);
  EXPECT_EQ(session.keyframes().size(), 70u);
  EXPECT_TRUE(fs::exists(session.keyframes().front().directory / "cloud.pcd"));
  EXPECT_FALSE(session.keyframes().front().directory.empty());
}

TEST_F(MappingTest, InvalidFramesAndCapacityDoNotPartiallyUpdateMapOrArchive)
{
  MappingSession session("odom", .1, 1, directory / "live");
  session.add(frame(0));
  EXPECT_THROW(session.add(frame(0)), std::invalid_argument);
  EXPECT_THROW(session.add(frame(2)), std::invalid_argument);
  auto next = frame(1);
  next.pose.translation().z() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(session.add(next), std::invalid_argument);
  EXPECT_THROW(session.add(frame(1, 1.0)), std::runtime_error);
  EXPECT_EQ(session.pointCount(), 1u);
  EXPECT_EQ(session.keyframes().size(), 1u);
  EXPECT_FALSE(fs::exists(directory / "live/keyframes/000000000001"));
  EXPECT_NO_THROW(session.add(frame(1)));
}

TEST_F(MappingTest, SnapshotRoundTripKeepsFramePoseCloudsAndDoesNotOverwrite)
{
  MappingSession session("continuous_odom", .1, 1000, directory / "live");
  session.add(frame(0, -.1));
  session.add(frame(1, 1));
  const auto snapshot = saveSnapshot(session.data(), directory / "saved");
  auto loaded = loadMap(snapshot, "ignored", 1000);
  EXPECT_EQ(loaded.frame, "continuous_odom");
  EXPECT_EQ(loaded.cloud->size(), session.pointCount());
  ASSERT_EQ(loaded.keyframes.size(), 2u);
  EXPECT_NEAR(loaded.keyframes[1].pose.translation().x(), 1, 1e-12);
  EXPECT_THROW(saveSnapshot(session.data(), snapshot), std::runtime_error);
  // A user may choose a directory inside an archive; never recursively copy that directory.
  const auto nested = session.keyframes()[0].directory / "snapshot";
  EXPECT_NO_THROW(saveSnapshot(session.data(), nested));
  EXPECT_FALSE(fs::exists(nested / "keyframes/000000000000/snapshot"));
  session.add(frame(2, 2));
  EXPECT_EQ(loadMap(snapshot, "ignored", 1000).keyframes.size(), 2u);
  const auto raw = loadMap(snapshot / "map.pcd", "raw_odom", 1000);
  EXPECT_EQ(raw.frame, "raw_odom");
  EXPECT_EQ(raw.cloud->size(), loaded.cloud->size());
  EXPECT_TRUE(raw.keyframes.empty());
  EXPECT_THROW(loadMap(snapshot, "odom", 1), std::runtime_error);
  fs::remove(snapshot / "keyframes/000000000000/cloud.pcd");
  EXPECT_THROW(loadMap(snapshot, "odom", 1000), std::runtime_error);
}

TEST_F(MappingTest, ArchiveWriteFailureLeavesMapAndHistoryUnchanged)
{
  MappingSession session("odom", .1, 1000, directory / "live");
  session.add(frame(0));
  fs::remove_all(directory / "live/keyframes");
  std::ofstream(directory / "live/keyframes") << "not a directory";
  EXPECT_THROW(session.add(frame(1, 1)), fs::filesystem_error);
  EXPECT_EQ(session.pointCount(), 1u);
  EXPECT_EQ(session.keyframes().size(), 1u);
}

TEST_F(MappingTest, ReadOnlyArchiveLoadValidatesContiguousRecords)
{
  MappingSession session("odom", .1, 1000, directory / "archive");
  session.add(frame(0));
  session.add(frame(1, 0.5));
  auto loaded = loadMap(session.directory(), "map", 1000);
  ASSERT_EQ(loaded.keyframes.size(), 2u);
  ASSERT_EQ(loaded.cloud->size(), 2u);
  EXPECT_EQ(loaded.frame, "odom");
  EXPECT_FALSE(fs::exists(session.directory() / "map.pcd"));
  EXPECT_THROW(loadMap(session.directory(), "map", 1), std::runtime_error);
  fs::rename(session.keyframes().back().directory, session.directory() / "keyframes/000000000003");
  EXPECT_ANY_THROW(loadMap(session.directory(), "map", 1000));
}

TEST_F(MappingTest, RemovesDynamicObstacleVoxelsSeenThroughByLaterKeyframes)
{
  MappingSession session("odom", 0.1, 10000, directory / "live", /*remove_dynamic_voxels=*/true);

  auto make_scan = [](uint64_t id, bool with_pedestrian) {
      Keyframe kf;
      kf.id = id;
      kf.stamp_ns = static_cast<int64_t>(id + 1) * 500000000;
      kf.sensor_frame = "laser";
      kf.pose.translation() = Eigen::Vector3d(0.0, 0.0, 0.25);
      auto cloud = std::make_shared<Cloud>();
      // Static wall at x=4.0m
      for (double y = -1.0; y <= 1.001; y += 0.1) {
        for (double z = 0.0; z <= 0.8; z += 0.1) {
          cloud->push_back(pcl::PointXYZ(4.0f, static_cast<float>(y), static_cast<float>(z)));
        }
      }
      // Dynamic pedestrian at x=2.0m, y=0.0m only in frame 0
      if (with_pedestrian) {
        cloud->push_back(pcl::PointXYZ(2.0f, 0.0f, 0.30f));
        cloud->push_back(pcl::PointXYZ(2.0f, 0.0f, 0.50f));
      }
      kf.cloud = cloud;
      return kf;
    };

  session.add(make_scan(0, /*with_pedestrian=*/true));
  session.add(make_scan(1, /*with_pedestrian=*/false));
  session.add(make_scan(2, /*with_pedestrian=*/false));

  const auto map = session.data();
  int ped_voxels = 0;
  int wall_voxels = 0;
  for (const auto & p : *map.cloud) {
    if (std::abs(p.x - 2.0f) < 0.3f) {++ped_voxels;}
    if (std::abs(p.x - 4.0f) < 0.3f) {++wall_voxels;}
  }
  EXPECT_EQ(ped_voxels, 0);
  EXPECT_GT(wall_voxels, 20);
}

TEST_F(MappingTest, FiltersSingleHitStrayVoxelsWhenMinVoxelPointsConfigured)
{
  MappingSession session(
    "odom", 0.1, 1000, directory / "live", /*remove_dynamic_voxels=*/false, /*min_voxel_points=*/2);

  auto kf0 = frame(0, 0.0);
  auto c0 = std::make_shared<Cloud>();
  c0->push_back(pcl::PointXYZ(1.0f, 0.0f, 0.5f));  // confirmed across 2 keyframes
  c0->push_back(pcl::PointXYZ(5.0f, 5.0f, 3.0f));  // single-hit stray point
  kf0.cloud = c0;
  session.add(kf0);
  // Before reaching min_voxel_points keyframes, initial map still renders non-empty
  EXPECT_EQ(session.data().cloud->size(), 2u);

  auto kf1 = frame(1, 0.0);
  auto c1 = std::make_shared<Cloud>();
  c1->push_back(pcl::PointXYZ(1.0f, 0.0f, 0.5f));
  kf1.cloud = c1;
  session.add(kf1);

  const auto map = session.data();
  ASSERT_EQ(map.cloud->size(), 1u);
  EXPECT_NEAR(map.cloud->front().x, 1.0f, 1e-4);
}
