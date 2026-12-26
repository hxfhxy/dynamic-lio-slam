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

TEST(LoopClosureDetectorTest, Rejects180DegreeFlippedMatchInSymmetricForwardLookingTunnel)
{
  LoopClosureConfig cfg;
  cfg.min_keyframe_gap = 10;
  cfg.min_travel_distance = 15.0;
  cfg.search_radius_xy = 10.0;
  cfg.submap_half_window = 2;
  cfg.gicp_voxel_leaf = 0.25;
  cfg.min_inlier_ratio = 0.55;
  cfg.max_fitness_rmse = 0.30;
  cfg.max_yaw_diff_rad = 0.7854;  // 45 deg

  LoopClosureDetector detector(cfg);

  // Build a symmetric cylindrical tunnel scan viewed by a forward-looking narrow-FOV LiDAR.
  auto makeForwardTunnelScan = []() {
      pcl::PointCloud<pcl::PointXYZ> scan;
      for (double x = 2.0; x <= 22.0; x += 0.5) {
        for (int a = 0; a < 36; ++a) {
          const double theta = 2.0 * M_PI * static_cast<double>(a) / 36.0;
          scan.emplace_back(
            static_cast<float>(x),
            static_cast<float>(3.0 * std::cos(theta)),
            static_cast<float>(3.0 * std::sin(theta)));
        }
      }
      return scan;
    };
  const auto forward_scan = makeForwardTunnelScan();

  std::vector<Eigen::Isometry3d> poses;
  std::vector<double> cum_dist;
  double dist_acc = 0.0;
  for (int i = 0; i < 15; ++i) {
    Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
    p.translation() = Eigen::Vector3d(2.0 * i, 0.0, 0.0);
    if (!poses.empty()) {
      dist_acc += (p.translation() - poses.back().translation()).norm();
    }
    poses.push_back(p);
    cum_dist.push_back(dist_acc);
    detector.addKeyframe(forward_scan);
  }

  // Return pass revisits x = 4.0 m facing the exact opposite direction (yaw = pi).
  // Scan Context sees identical forward cones (sc_yaw ~= 0), which must NOT produce a flipped loop.
  Eigen::Isometry3d reverse_pose = Eigen::Isometry3d::Identity();
  reverse_pose.translation() = Eigen::Vector3d(4.0, 0.0, 0.0);
  reverse_pose.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  poses.push_back(reverse_pose);
  cum_dist.push_back(dist_acc + 30.0);
  detector.addKeyframe(forward_scan);

  const auto match = detector.detect(15, poses, cum_dist);
  EXPECT_FALSE(match.has_value());
}

TEST(LoopClosureDetectorTest, DetectsReverseTunnelSubmapLoopWithDegeneracyProtectionAndCorrectYaw)
{
  LoopClosureConfig cfg;
  cfg.min_keyframe_gap = 12;
  cfg.min_travel_distance = 25.0;
  cfg.search_radius_xy = 10.0;
  cfg.submap_half_window = 2;
  cfg.gicp_voxel_leaf = 0.25;
  cfg.min_inlier_ratio = 0.55;
  cfg.max_fitness_rmse = 0.30;
  cfg.max_yaw_diff_rad = 0.7854;
  cfg.enable_submap_revisit = true;
  cfg.submap_spatial_radius = 18.0;
  cfg.submap_attempt_stride = 1;
  cfg.degeneracy_ratio_thresh = 0.08;

  LoopClosureDetector detector(cfg);

  // Build a cylindrical tunnel with a flat floor along world X in [-10, 70] m, radius 3.0 m.
  // Each forward-looking scan sees only [2, 20] m ahead of the true sensor pose.
  auto makeForwardScan = [](const Eigen::Isometry3d & true_pose) {
      pcl::PointCloud<pcl::PointXYZ> scan;
      const Eigen::Isometry3d inv = true_pose.inverse();
      const double cx = true_pose.translation().x();
      const int x_lo = static_cast<int>(std::floor((cx - 22.0) / 0.5));
      const int x_hi = static_cast<int>(std::ceil((cx + 22.0) / 0.5));
      for (int ix = x_lo; ix <= x_hi; ++ix) {
        const double wx = 0.5 * ix;
        for (int a = 0; a < 36; ++a) {
          const double theta = 2.0 * M_PI * static_cast<double>(a) / 36.0;
          const double wy = 3.0 * std::cos(theta);
          const double wz = std::max(-2.1, 3.0 * std::sin(theta));
          const Eigen::Vector3d lp = inv * Eigen::Vector3d(wx, wy, wz);
          if (lp.x() >= 2.0 && lp.x() <= 20.0) {
            scan.emplace_back(
              static_cast<float>(lp.x()), static_cast<float>(lp.y()), static_cast<float>(lp.z()));
          }
        }
      }
      return scan;
    };

  std::vector<Eigen::Isometry3d> poses;
  std::vector<double> cum_dist;
  double dist_acc = 0.0;
  // Outbound pass: x = 0 -> 44 m (23 frames, yaw = 0)
  for (int i = 0; i <= 22; ++i) {
    Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
    p.translation() = Eigen::Vector3d(2.0 * i, 0.0, 0.0);
    if (!poses.empty()) {dist_acc += (p.translation() - poses.back().translation()).norm();}
    poses.push_back(p);
    cum_dist.push_back(dist_acc);
    detector.addKeyframe(makeForwardScan(p));
  }
  // Return pass: x = 44 -> 14 m (16 frames, yaw = pi), with a +0.45 m Y and -0.25 m Z odom drift
  const Eigen::Vector3d drift(0.0, 0.45, -0.25);
  for (int i = 0; i <= 15; ++i) {
    Eigen::Isometry3d true_p = Eigen::Isometry3d::Identity();
    true_p.translation() = Eigen::Vector3d(44.0 - 2.0 * i, 0.0, 0.0);
    true_p.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    Eigen::Isometry3d odom_p = true_p;
    odom_p.translation() += drift;
    dist_acc += 2.0;
    poses.push_back(odom_p);
    cum_dist.push_back(dist_acc);
    detector.addKeyframe(makeForwardScan(true_p));
  }

  const size_t cur_idx = poses.size() - 1;  // true x = 14 m, yaw = pi
  const auto match = detector.detect(cur_idx, poses, cum_dist);
  ASSERT_TRUE(match.has_value());
  EXPECT_EQ(match->to_id, cur_idx);
  EXPECT_LE(match->from_id, 12u);

  // Must preserve the true ~180 deg reverse heading (NOT flipped to 0 deg!)
  const double rel_yaw = std::atan2(
    match->relative_pose.linear()(1, 0), match->relative_pose.linear()(0, 0));
  const double yaw_err = std::atan2(std::sin(rel_yaw - M_PI), std::cos(rel_yaw - M_PI));
  EXPECT_LT(std::abs(yaw_err), 0.08);

  // Radial Y & Z drift (+0.45, -0.25) must be eliminated in predicted `to` pose!
  const Eigen::Vector3d pred_pos = (poses[match->from_id] * match->relative_pose).translation();
  EXPECT_NEAR(pred_pos.y(), 0.0, 0.08);
  EXPECT_NEAR(pred_pos.z(), 0.0, 0.08);

  // Longitudinal X axis must be attenuated while radial Y & Z keep full weight!
  EXPECT_LT(match->translation_info_scale(0, 0), 0.05);
  EXPECT_GT(match->translation_info_scale(1, 1), 0.90);
  EXPECT_GT(match->translation_info_scale(2, 2), 0.90);
}

TEST(LoopClosureDetectorTest, RejectsSubmapCandidateWhenObservableAxisHasNotConverged)
{
  // Build two overlapping cylindrical tunnel submaps with a large radial offset (Y=+0.85 m,
  // Z=-0.45 m) and generous verify distance so raw overlap would pass even after 1 iteration,
  // while the strong radial axes are STILL moving substantially between iteration 1 and 2.
  auto makeTunnelSubmap = []() {
      auto cloud = std::make_shared<LoopClosureDetector::Cloud>();
      for (double x = -15.0; x <= 15.0; x += 0.5) {
        for (int a = 0; a < 36; ++a) {
          const double theta = 2.0 * M_PI * static_cast<double>(a) / 36.0;
          const double wy = 3.0 * std::cos(theta);
          const double wz = std::max(-2.1, 3.0 * std::sin(theta));
          cloud->emplace_back(
            static_cast<float>(x), static_cast<float>(wy), static_cast<float>(wz));
        }
      }
      return cloud;
    };

  const auto target = makeTunnelSubmap();
  const auto query = makeTunnelSubmap();

  Eigen::Isometry3d bad_guess = Eigen::Isometry3d::Identity();
  bad_guess.translation() = Eigen::Vector3d(0.0, 1.15, -0.65);
  bad_guess.linear() = (Eigen::AngleAxisd(M_PI + 0.30, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(0.14, Eigen::Vector3d::UnitY())).toRotationMatrix();

  // Counterexample: truncated at 2 iterations -> raw overlap already > 90%, yet strong radial
  // Y/Z and yaw axes are STILL moving by ~17 cm / 0.048 rad per iteration and MUST be rejected!
  LoopClosureConfig cfg_unconverged;
  cfg_unconverged.gicp_max_iterations = 2;
  cfg_unconverged.gicp_max_correspondence_distance = 2.5;
  cfg_unconverged.verify_inlier_distance = 1.2;
  cfg_unconverged.min_inlier_ratio = 0.50;
  cfg_unconverged.max_fitness_rmse = 0.80;
  cfg_unconverged.max_tilt_rad = 0.50;
  cfg_unconverged.degeneracy_ratio_thresh = 0.08;
  LoopClosureDetector det_unconverged(cfg_unconverged);

  Eigen::Isometry3d refined = Eigen::Isometry3d::Identity();
  double inlier_ratio = 0.0;
  double rmse = 0.0;
  Eigen::Matrix<double, 6, 6> hessian = Eigen::Matrix<double, 6, 6>::Zero();
  EXPECT_FALSE(det_unconverged.verifyWithGicp(
    target, query, bad_guess, refined, inlier_ratio, rmse, &hessian, true));

  // Same exact clouds & initial guess with full 25 iterations: observable radial axes converge!
  LoopClosureConfig cfg_converged = cfg_unconverged;
  cfg_converged.gicp_max_iterations = 25;
  LoopClosureDetector det_converged(cfg_converged);
  EXPECT_TRUE(det_converged.verifyWithGicp(
    target, query, bad_guess, refined, inlier_ratio, rmse, &hessian, true));
  EXPECT_NEAR(refined.translation().y(), 0.0, 0.06);
  EXPECT_NEAR(refined.translation().z(), 0.0, 0.06);
}

TEST(LoopClosureDetectorTest, ZeroDegeneracyThresholdAllowsConvergedReverseSubmapWithIdentityWeights)
{
  LoopClosureConfig cfg;
  cfg.min_keyframe_gap = 12;
  cfg.min_travel_distance = 25.0;
  cfg.search_radius_xy = 10.0;
  cfg.submap_half_window = 2;
  cfg.gicp_voxel_leaf = 0.25;
  cfg.min_inlier_ratio = 0.55;
  cfg.max_fitness_rmse = 0.30;
  cfg.max_yaw_diff_rad = 0.7854;
  cfg.enable_submap_revisit = true;
  cfg.submap_spatial_radius = 18.0;
  cfg.submap_attempt_stride = 1;
  cfg.degeneracy_ratio_thresh = 0.0;  // Disable degeneracy attenuation uniformly

  LoopClosureDetector detector(cfg);

  // Build a non-degenerate forward-looking corridor with transverse pillars/ribs every 6 m
  // so full 6-DOF GICP converges cleanly even during a 180 deg reverse revisit.
  auto makeRibbedForwardScan = [](const Eigen::Isometry3d & true_pose) {
      pcl::PointCloud<pcl::PointXYZ> scan;
      const Eigen::Isometry3d inv = true_pose.inverse();
      const double cx = true_pose.translation().x();
      const int x_lo = static_cast<int>(std::floor((cx - 22.0) / 0.5));
      const int x_hi = static_cast<int>(std::ceil((cx + 22.0) / 0.5));
      for (int ix = x_lo; ix <= x_hi; ++ix) {
        const double wx = 0.5 * ix;
        for (int a = 0; a < 36; ++a) {
          const double theta = 2.0 * M_PI * static_cast<double>(a) / 36.0;
          const double wy = 3.0 * std::cos(theta);
          const double wz = std::max(-2.1, 3.0 * std::sin(theta));
          const Eigen::Vector3d lp = inv * Eigen::Vector3d(wx, wy, wz);
          if (lp.x() >= 2.0 && lp.x() <= 20.0) {
            scan.emplace_back(
              static_cast<float>(lp.x()), static_cast<float>(lp.y()), static_cast<float>(lp.z()));
          }
        }
        // Asymmetric transverse pillars providing strong longitudinal X constraint
        if (ix % 12 == 0) {
          for (double wy = -2.8; wy <= -1.2; wy += 0.35) {
            for (double wz = -1.8; wz <= 1.8; wz += 0.35) {
              const Eigen::Vector3d lp = inv * Eigen::Vector3d(wx, wy, wz);
              if (lp.x() >= 2.0 && lp.x() <= 20.0) {
                scan.emplace_back(
                  static_cast<float>(lp.x()), static_cast<float>(lp.y()), static_cast<float>(lp.z()));
              }
            }
          }
        }
      }
      return scan;
    };

  std::vector<Eigen::Isometry3d> poses;
  std::vector<double> cum_dist;
  double dist_acc = 0.0;
  for (int i = 0; i <= 22; ++i) {
    Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
    p.translation() = Eigen::Vector3d(2.0 * i, 0.0, 0.0);
    if (!poses.empty()) {dist_acc += (p.translation() - poses.back().translation()).norm();}
    poses.push_back(p);
    cum_dist.push_back(dist_acc);
    detector.addKeyframe(makeRibbedForwardScan(p));
  }
  const Eigen::Vector3d drift(0.35, 0.30, -0.20);
  for (int i = 0; i <= 15; ++i) {
    Eigen::Isometry3d true_p = Eigen::Isometry3d::Identity();
    true_p.translation() = Eigen::Vector3d(44.0 - 2.0 * i, 0.0, 0.0);
    true_p.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Eigen::Isometry3d odom_p = true_p;
    odom_p.translation() += drift;
    dist_acc += 2.0;
    poses.push_back(odom_p);
    cum_dist.push_back(dist_acc);
    detector.addKeyframe(makeRibbedForwardScan(true_p));
  }

  const size_t cur_idx = poses.size() - 1;
  const auto match = detector.detect(cur_idx, poses, cum_dist);
  ASSERT_TRUE(match.has_value());
  EXPECT_TRUE(match->translation_info_scale.isApprox(Eigen::Matrix3d::Identity(), 1e-12));
  EXPECT_TRUE(match->rotation_info_scale.isApprox(Eigen::Matrix3d::Identity(), 1e-12));
  const Eigen::Vector3d pred_pos = (poses[match->from_id] * match->relative_pose).translation();
  EXPECT_NEAR(pred_pos.x(), 14.0, 0.08);
  EXPECT_NEAR(pred_pos.y(), 0.0, 0.08);
  EXPECT_NEAR(pred_pos.z(), 0.0, 0.08);
}

}  // namespace
}  // namespace my_nav2_mapping
