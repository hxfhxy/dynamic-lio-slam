#include <cmath>
#include <vector>
#include <gtest/gtest.h>
#include "my_nav2_mapping/loop_closure_detector.hpp"

namespace my_nav2_mapping
{
namespace
{

pcl::PointCloud<pcl::PointXYZ> buildAsymmetricIntersectionCloud()
{
  // 构造具有非对称建筑、灯柱和路面的三维场景点云，确保偏航角唯一可辨识
  pcl::PointCloud<pcl::PointXYZ> cloud;
  // 地面
  for (double x = -18.0; x <= 18.0; x += 0.6) {
    for (double y = -18.0; y <= 18.0; y += 0.6) {
      cloud.emplace_back(static_cast<float>(x), static_cast<float>(y), -1.2f);
    }
  }
  auto addWall = [&](double x0, double y0, double x1, double y1, double z_max) {
      const double len = std::hypot(x1 - x0, y1 - y0);
      const int steps = std::max(2, static_cast<int>(len / 0.35));
      for (int i = 0; i <= steps; ++i) {
        const double t = static_cast<double>(i) / steps;
        const double x = x0 + (x1 - x0) * t;
        const double y = y0 + (y1 - y0) * t;
        for (double z = -1.0; z <= z_max; z += 0.35) {
          cloud.emplace_back(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        }
      }
    };
  // 北侧高楼（y=+8, 高 6m），东侧矮墙（x=+11, 高 2.5m），西南角立柱
  addWall(-12.0, 8.0, 10.0, 8.0, 6.0);
  addWall(11.0, -8.0, 11.0, 7.0, 2.5);
  addWall(-9.0, -10.0, -4.0, -10.0, 4.2);
  addWall(-9.0, -10.0, -9.0, -3.0, 4.2);
  return cloud;
}

pcl::PointCloud<pcl::PointXYZ> transformCloud(
  const pcl::PointCloud<pcl::PointXYZ> & cloud,
  const Eigen::Isometry3d & pose_sensor_from_world)
{
  pcl::PointCloud<pcl::PointXYZ> out;
  out.reserve(cloud.size());
  for (const auto & p : cloud.points) {
    const Eigen::Vector3d q = pose_sensor_from_world * Eigen::Vector3d(p.x, p.y, p.z);
    out.emplace_back(static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()));
  }
  return out;
}

TEST(LoopClosureDetectorTest, ScanContextRecoversLargeYawRotation)
{
  LoopClosureConfig cfg;
  const auto scene = buildAsymmetricIntersectionCloud();
  const auto sc0 = computeScanContext(scene, cfg);

  // 机器人绕 Z 旋转 +120 度观察同一路口（传感器系下点云反旋 -120 度）
  const double true_yaw = 2.0 * M_PI / 3.0;
  Eigen::Isometry3d sensor_pose = Eigen::Isometry3d::Identity();
  sensor_pose.linear() = Eigen::AngleAxisd(true_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto rotated_scan = transformCloud(scene, sensor_pose.inverse());
  const auto sc1 = computeScanContext(rotated_scan, cfg);

  const auto [dist, est_yaw] = compareScanContext(sc0, sc1);
  EXPECT_LT(dist, 0.12);
  double yaw_err = std::atan2(std::sin(est_yaw - true_yaw), std::cos(est_yaw - true_yaw));
  EXPECT_LT(std::abs(yaw_err), 0.18);
}

TEST(LoopClosureDetectorTest, DetectsAndVerifiesLoopUnderVerticalDrift)
{
  LoopClosureConfig cfg;
  cfg.min_keyframe_gap = 10;
  cfg.min_travel_distance = 15.0;
  cfg.search_radius_xy = 10.0;
  cfg.submap_half_window = 2;
  cfg.gicp_voxel_leaf = 0.30;
  cfg.min_inlier_ratio = 0.55;
  cfg.max_fitness_rmse = 0.30;

  LoopClosureDetector detector(cfg);
  const auto scene = buildAsymmetricIntersectionCloud();

  // 构造 16 帧：前 5 帧在起点路口，中间走远，最后 1 帧回到起点但带 (-1.0, +0.6, -2.8 m) 开环漂移
  std::vector<Eigen::Isometry3d> poses;
  std::vector<double> cum_dist;
  double dist_acc = 0.0;
  for (int i = 0; i < 15; ++i) {
    Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
    p.translation() = Eigen::Vector3d(i < 5 ? 0.5 * i : 2.0 + 3.0 * (i - 4), 0.0, 0.0);
    if (!poses.empty()) {
      dist_acc += (p.translation() - poses.back().translation()).norm();
    }
    poses.push_back(p);
    cum_dist.push_back(dist_acc);
    detector.addKeyframe(transformCloud(scene, p.inverse()));
  }

  // 第 15 帧真实位姿回到 (0.8, -0.3, 0.05, yaw=+0.15)，但开环里程计位姿漂移了 (-1.0, +0.6, -2.8 m)
  Eigen::Isometry3d true_end = Eigen::Isometry3d::Identity();
  true_end.linear() = Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  true_end.translation() = Eigen::Vector3d(0.8, -0.3, 0.05);

  Eigen::Isometry3d drifted_end = true_end;
  drifted_end.translation() += Eigen::Vector3d(-1.0, 0.6, -2.8);
  poses.push_back(drifted_end);
  cum_dist.push_back(dist_acc + 30.0);
  detector.addKeyframe(transformCloud(scene, true_end.inverse()));

  const auto match = detector.detect(15, poses, cum_dist);
  ASSERT_TRUE(match.has_value());
  EXPECT_LE(match->from_id, 4u);
  EXPECT_EQ(match->to_id, 15u);
  EXPECT_GT(match->inlier_ratio, 0.70);
  EXPECT_LT(match->fitness_rmse, 0.15);

  // 验证估计出的相对位姿 T_from_to 与真实位姿误差 < 10 cm
  const Eigen::Isometry3d true_rel = poses[match->from_id].inverse() * true_end;
  const double trans_err = (match->relative_pose.translation() - true_rel.translation()).norm();
  EXPECT_LT(trans_err, 0.10);
}

}  // namespace
}  // namespace my_nav2_mapping
