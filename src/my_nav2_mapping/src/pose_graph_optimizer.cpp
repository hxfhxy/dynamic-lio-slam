#include "my_nav2_mapping/pose_graph_optimizer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

namespace my_nav2_mapping
{
namespace
{

Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(),
    v.z(), 0.0, -v.x(),
    -v.y(), v.x(), 0.0;
  return m;
}

Eigen::Matrix3d expSO3(const Eigen::Vector3d & phi)
{
  const double theta = phi.norm();
  const Eigen::Matrix3d K = skew(phi);
  if (theta < 1e-7) {
    return Eigen::Matrix3d::Identity() + K + 0.5 * K * K;
  }
  const double theta2 = theta * theta;
  return Eigen::Matrix3d::Identity() +
         (std::sin(theta) / theta) * K +
         ((1.0 - std::cos(theta)) / theta2) * (K * K);
}

Eigen::Vector3d logSO3(const Eigen::Matrix3d & R)
{
  const double cos_theta = std::clamp(0.5 * (R.trace() - 1.0), -1.0, 1.0);
  const double theta = std::acos(cos_theta);
  if (theta < 1e-7) {
    return 0.5 * Eigen::Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  }
  if (M_PI - theta < 1e-4) {
    // 接近 pi 时通过特征轴提取稳定旋转向量，避免 sin(theta) 接近 0 放大数值误差
    Eigen::AngleAxisd aa(R);
    return aa.angle() * aa.axis();
  }
  const double scale = theta / (2.0 * std::sin(theta));
  return scale * Eigen::Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
}

Eigen::Matrix3d leftJacobianSO3(const Eigen::Vector3d & phi)
{
  const double theta = phi.norm();
  const Eigen::Matrix3d K = skew(phi);
  if (theta < 1e-7) {
    return Eigen::Matrix3d::Identity() + 0.5 * K + (1.0 / 6.0) * (K * K);
  }
  const double theta2 = theta * theta;
  const double theta3 = theta2 * theta;
  return Eigen::Matrix3d::Identity() +
         ((1.0 - std::cos(theta)) / theta2) * K +
         ((theta - std::sin(theta)) / theta3) * (K * K);
}

Eigen::Matrix3d invLeftJacobianSO3(const Eigen::Vector3d & phi)
{
  const double theta = phi.norm();
  const Eigen::Matrix3d K = skew(phi);
  if (theta < 1e-7) {
    return Eigen::Matrix3d::Identity() - 0.5 * K + (1.0 / 12.0) * (K * K);
  }
  const double half = 0.5 * theta;
  const double cot_half = std::cos(half) / std::sin(half);
  const double coeff = (1.0 - half * cot_half) / (theta * theta);
  return Eigen::Matrix3d::Identity() - 0.5 * K + coeff * (K * K);
}

double huberWeight(double norm_r, double delta)
{
  if (delta <= 0.0 || norm_r <= delta) {
    return 1.0;
  }
  return delta / norm_r;
}

double huberLoss(double sq_r, double delta)
{
  const double r = std::sqrt(std::max(0.0, sq_r));
  if (delta <= 0.0 || r <= delta) {
    return 0.5 * sq_r;
  }
  return delta * (r - 0.5 * delta);
}

double computeTotalCost(
  const std::vector<Eigen::Isometry3d> & poses,
  const std::vector<PoseGraphEdge> & edges,
  double huber_delta)
{
  double total = 0.0;
  for (const auto & edge : edges) {
    if (edge.from >= poses.size() || edge.to >= poses.size()) {continue;}
    const Eigen::Isometry3d err_pose =
      edge.measurement.inverse() * poses[edge.from].inverse() * poses[edge.to];
    const Vector6d e = logSE3(err_pose);
    const double sq = e.transpose() * edge.information * e;
    total += edge.robust ? huberLoss(sq, huber_delta) : 0.5 * sq;
  }
  return total;
}

Eigen::Isometry3d reorthogonalize(const Eigen::Isometry3d & pose)
{
  Eigen::Isometry3d clean = Eigen::Isometry3d::Identity();
  Eigen::Quaterniond q(pose.linear());
  q.normalize();
  clean.linear() = q.toRotationMatrix();
  clean.translation() = pose.translation();
  return clean;
}

}  // namespace

Eigen::Isometry3d expSE3(const Vector6d & xi)
{
  const Eigen::Vector3d rho = xi.head<3>();
  const Eigen::Vector3d phi = xi.tail<3>();
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = expSO3(phi);
  pose.translation() = leftJacobianSO3(phi) * rho;
  return pose;
}

Vector6d logSE3(const Eigen::Isometry3d & pose)
{
  const Eigen::Vector3d phi = logSO3(pose.linear());
  const Eigen::Vector3d rho = invLeftJacobianSO3(phi) * pose.translation();
  Vector6d xi;
  xi.head<3>() = rho;
  xi.tail<3>() = phi;
  return xi;
}

Matrix6d adjointSE3(const Eigen::Isometry3d & pose)
{
  const Eigen::Matrix3d R = pose.linear();
  const Eigen::Vector3d t = pose.translation();
  Matrix6d Ad = Matrix6d::Zero();
  Ad.block<3, 3>(0, 0) = R;
  Ad.block<3, 3>(0, 3) = skew(t) * R;
  Ad.block<3, 3>(3, 3) = R;
  return Ad;
}

Matrix6d invRightJacobianSE3(const Vector6d & xi)
{
  const Eigen::Vector3d rho = xi.head<3>();
  const Eigen::Vector3d phi = xi.tail<3>();
  Matrix6d ad = Matrix6d::Zero();
  ad.block<3, 3>(0, 0) = skew(phi);
  ad.block<3, 3>(0, 3) = skew(rho);
  ad.block<3, 3>(3, 3) = skew(phi);
  return Matrix6d::Identity() + 0.5 * ad + (1.0 / 12.0) * (ad * ad);
}

PoseGraphResult PoseGraphOptimizer::optimize(
  std::vector<Eigen::Isometry3d> & poses,
  const std::vector<PoseGraphEdge> & edges,
  const PoseGraphOptions & options)
{
  PoseGraphResult result;
  const size_t n = poses.size();
  if (n < 2 || edges.empty()) {
    result.converged = true;
    return result;
  }

  std::vector<Eigen::Vector3d> initial_translations(n);
  for (size_t i = 0; i < n; ++i) {
    poses[i] = reorthogonalize(poses[i]);
    initial_translations[i] = poses[i].translation();
  }

  double current_cost = computeTotalCost(poses, edges, options.huber_delta);
  result.initial_cost = current_cost;
  result.final_cost = current_cost;

  const int dim = static_cast<int>(6 * n);
  double lambda = std::max(1e-9, options.initial_lambda);

  for (int iter = 0; iter < options.max_iterations; ++iter) {
    std::vector<Eigen::Triplet<double>> triplets;
    triplets.reserve(edges.size() * 144 + 6);
    Eigen::VectorXd rhs = Eigen::VectorXd::Zero(dim);
    Eigen::VectorXd diag = Eigen::VectorXd::Zero(dim);

    auto addBlock = [&](size_t row_node, size_t col_node, const Matrix6d & blk) {
      const int r0 = static_cast<int>(6 * row_node);
      const int c0 = static_cast<int>(6 * col_node);
      for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) {
          const double v = blk(r, c);
          if (std::abs(v) > 0.0) {
            triplets.emplace_back(r0 + r, c0 + c, v);
          }
        }
        if (row_node == col_node) {
          diag(r0 + r) += blk(r, r);
        }
      }
    };

    // 锚定节点 0（先验权重 1e9），消除整体刚体自由度
    for (int k = 0; k < 6; ++k) {
      triplets.emplace_back(k, k, 1e9);
      diag(k) += 1e9;
    }

    for (const auto & edge : edges) {
      if (edge.from >= n || edge.to >= n || edge.from == edge.to) {continue;}
      const Eigen::Isometry3d t_ji = poses[edge.to].inverse() * poses[edge.from];
      const Eigen::Isometry3d err_pose = edge.measurement.inverse() * t_ji.inverse();
      const Vector6d e = logSE3(err_pose);
      const double sq = std::max(0.0, static_cast<double>(e.transpose() * edge.information * e));
      const double w = edge.robust ? huberWeight(std::sqrt(sq), options.huber_delta) : 1.0;

      const Matrix6d info = w * edge.information;
      const Matrix6d Jr_inv = invRightJacobianSE3(e);
      const Matrix6d J_j = Jr_inv;
      const Matrix6d J_i = -Jr_inv * adjointSE3(t_ji);

      const Matrix6d H_ii = J_i.transpose() * info * J_i;
      const Matrix6d H_jj = J_j.transpose() * info * J_j;
      const Matrix6d H_ij = J_i.transpose() * info * J_j;

      addBlock(edge.from, edge.from, H_ii);
      addBlock(edge.to, edge.to, H_jj);
      addBlock(edge.from, edge.to, H_ij);
      addBlock(edge.to, edge.from, H_ij.transpose());

      rhs.segment<6>(static_cast<int>(6 * edge.from)) -= J_i.transpose() * info * e;
      rhs.segment<6>(static_cast<int>(6 * edge.to)) -= J_j.transpose() * info * e;
    }

    // LM 阻尼对角项
    for (int k = 0; k < dim; ++k) {
      const double damp = lambda * std::max(1.0, diag(k));
      triplets.emplace_back(k, k, damp);
    }

    Eigen::SparseMatrix<double> H(dim, dim);
    H.setFromTriplets(triplets.begin(), triplets.end());

    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
    solver.compute(H);
    if (solver.info() != Eigen::Success) {
      lambda = std::min(lambda * 10.0, 1e8);
      continue;
    }

    const Eigen::VectorXd delta = solver.solve(rhs);
    if (solver.info() != Eigen::Success || !delta.allFinite()) {
      lambda = std::min(lambda * 10.0, 1e8);
      continue;
    }

    std::vector<Eigen::Isometry3d> candidate(n);
    candidate[0] = poses[0];
    double max_step = 0.0;
    for (size_t i = 1; i < n; ++i) {
      const Vector6d dx = delta.segment<6>(static_cast<int>(6 * i));
      max_step = std::max(max_step, dx.lpNorm<Eigen::Infinity>());
      candidate[i] = reorthogonalize(poses[i] * expSE3(dx));
    }

    const double new_cost = computeTotalCost(candidate, edges, options.huber_delta);
    result.iterations = iter + 1;
    if (new_cost <= current_cost + 1e-12) {
      poses = std::move(candidate);
      const double improvement = current_cost - new_cost;
      current_cost = new_cost;
      result.final_cost = current_cost;
      lambda = std::max(lambda * 0.3, 1e-9);
      if (max_step < options.convergence_step ||
        (improvement < 1e-9 * std::max(1.0, current_cost) && max_step < 1e-3))
      {
        result.converged = true;
        break;
      }
    } else {
      lambda = std::min(lambda * 10.0, 1e8);
      if (lambda >= 1e8) {
        break;
      }
    }
  }

  double max_corr = 0.0;
  for (size_t i = 0; i < n; ++i) {
    max_corr = std::max(max_corr, (poses[i].translation() - initial_translations[i]).norm());
  }
  result.max_pose_correction_m = max_corr;
  return result;
}

}  // namespace my_nav2_mapping
