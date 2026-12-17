#include <cmath>
#include <vector>
#include <gtest/gtest.h>
#include "my_nav2_mapping/pose_graph_optimizer.hpp"

namespace my_nav2_mapping
{
namespace
{

Eigen::Isometry3d makePose(double x, double y, double z, double roll, double pitch, double yaw)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = (
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  pose.translation() = Eigen::Vector3d(x, y, z);
  return pose;
}

TEST(PoseGraphOptimizerTest, ExpLogRoundTripAndJacobiansMatchFiniteDifference)
{
  Vector6d xi;
  xi << 0.42, -0.31, 0.18, 0.15, -0.22, 0.35;
  const Eigen::Isometry3d pose = expSE3(xi);
  const Vector6d recovered = logSE3(pose);
  EXPECT_LT((xi - recovered).norm(), 1e-10);

  // 用中心差分校验右扰动雅可比 J_i 与 J_j
  const Eigen::Isometry3d T_i = makePose(1.2, -0.8, 0.3, 0.08, -0.05, 0.6);
  const Eigen::Isometry3d T_j = makePose(3.5, 1.1, 0.9, -0.04, 0.07, 1.1);
  const Eigen::Isometry3d Z_ij = makePose(2.1, 1.8, 0.5, -0.10, 0.09, 0.45);

  auto residual = [&](const Eigen::Isometry3d & a, const Eigen::Isometry3d & b) {
      return logSE3(Z_ij.inverse() * a.inverse() * b);
    };

  const Vector6d e0 = residual(T_i, T_j);
  const Matrix6d Jr_inv = invRightJacobianSE3(e0);
  const Matrix6d J_j_ana = Jr_inv;
  const Matrix6d J_i_ana = -Jr_inv * adjointSE3(T_j.inverse() * T_i);

  Matrix6d J_i_num = Matrix6d::Zero();
  Matrix6d J_j_num = Matrix6d::Zero();
  const double eps = 1e-6;
  for (int k = 0; k < 6; ++k) {
    Vector6d d = Vector6d::Zero();
    d(k) = eps;
    J_i_num.col(k) = (residual(T_i * expSE3(d), T_j) - residual(T_i * expSE3(-d), T_j)) / (2.0 * eps);
    J_j_num.col(k) = (residual(T_i, T_j * expSE3(d)) - residual(T_i, T_j * expSE3(-d))) / (2.0 * eps);
  }
  EXPECT_LT((J_i_ana - J_i_num).norm(), 1e-3);
  EXPECT_LT((J_j_ana - J_j_num).norm(), 1e-3);
}

TEST(PoseGraphOptimizerTest, ClosesSixDofLoopWithLargeVerticalAndHorizontalDrift)
{
  // 构造 60 个关键帧的闭合方环（边长 30 m，总长 120 m），注入类似 KITTI 07 的累计 XY/Z/yaw 漂移
  constexpr size_t kN = 60;
  std::vector<Eigen::Isometry3d> gt(kN);
  const double radius = 20.0;
  for (size_t i = 0; i < kN; ++i) {
    const double ang = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(kN);
    const double x = radius * std::sin(ang);
    const double y = radius * (1.0 - std::cos(ang));
    const double z = 0.5 * std::sin(ang);
    gt[i] = makePose(x, y, z, 0.0, 0.0, ang);
  }

  // 每步注入系统漂移（累计回到终点时 Z 漂移约 -3.0 m，XY 漂移约 1.5 m）
  const Eigen::Isometry3d step_drift = makePose(0.02, -0.015, -0.05, 0.0005, -0.0008, 0.004);
  std::vector<Eigen::Isometry3d> odom(kN);
  odom[0] = gt[0];
  std::vector<PoseGraphEdge> edges;
  const Matrix6d odom_info = Matrix6d::Identity() * 100.0;
  for (size_t i = 1; i < kN; ++i) {
    const Eigen::Isometry3d true_rel = gt[i - 1].inverse() * gt[i];
    const Eigen::Isometry3d noisy_rel = true_rel * step_drift;
    odom[i] = odom[i - 1] * noisy_rel;
    edges.push_back(PoseGraphEdge{i - 1, i, noisy_rel, odom_info, false});
  }

  // 确认开环终点确实存在明显错位
  const double open_loop_gap = (odom.back().translation() - gt.back().translation()).norm();
  ASSERT_GT(open_loop_gap, 2.0);

  // 加入最后 1 帧与第 0 帧的精确 6-DoF 回环约束
  const Eigen::Isometry3d loop_rel = gt[0].inverse() * gt.back();
  edges.push_back(PoseGraphEdge{0, kN - 1, loop_rel, Matrix6d::Identity() * 200.0, true});

  std::vector<Eigen::Isometry3d> optimized = odom;
  const auto res = PoseGraphOptimizer::optimize(optimized, edges);
  EXPECT_TRUE(res.converged);
  EXPECT_LT(res.final_cost, res.initial_cost * 0.1);
  EXPECT_GT(res.max_pose_correction_m, 1.0);

  // 闭环后终点误差与整体 RMSE 都应大幅下降
  const double closed_end_err = (optimized.back().translation() - gt.back().translation()).norm();
  EXPECT_LT(closed_end_err, 0.25);
  double open_sq = 0.0;
  double closed_sq = 0.0;
  for (size_t i = 0; i < kN; ++i) {
    open_sq += (odom[i].translation() - gt[i].translation()).squaredNorm();
    closed_sq += (optimized[i].translation() - gt[i].translation()).squaredNorm();
  }
  EXPECT_LT(std::sqrt(closed_sq / kN), std::sqrt(open_sq / kN) * 0.35);
}

TEST(PoseGraphOptimizerTest, HuberKernelResistsOutlierLoopEdge)
{
  constexpr size_t kN = 20;
  std::vector<Eigen::Isometry3d> poses(kN);
  std::vector<PoseGraphEdge> edges;
  for (size_t i = 0; i < kN; ++i) {
    poses[i] = makePose(static_cast<double>(i), 0.0, 0.0, 0.0, 0.0, 0.0);
    if (i > 0) {
      edges.push_back(PoseGraphEdge{
        i - 1, i, makePose(1.0, 0.0, 0.0, 0.0, 0.0, 0.0), Matrix6d::Identity() * 100.0, false});
    }
  }
  // 注入一条完全错误的 15 m 假回环边（分别对比无鲁棒核 vs 有鲁棒核）
  PoseGraphEdge bad_edge{0, kN - 1, makePose(4.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    Matrix6d::Identity() * 100.0, true};
  auto edges_robust = edges;
  edges_robust.push_back(bad_edge);
  auto edges_l2 = edges;
  bad_edge.robust = false;
  edges_l2.push_back(bad_edge);

  auto poses_robust = poses;
  auto poses_l2 = poses;
  PoseGraphOptions opts;
  opts.huber_delta = 1.5;
  PoseGraphOptimizer::optimize(poses_robust, edges_robust, opts);
  PoseGraphOptimizer::optimize(poses_l2, edges_l2, opts);

  const double err_robust = (poses_robust.back().translation() - poses.back().translation()).norm();
  const double err_l2 = (poses_l2.back().translation() - poses.back().translation()).norm();
  EXPECT_LT(err_robust, err_l2 * 0.35);
}

}  // namespace
}  // namespace my_nav2_mapping
