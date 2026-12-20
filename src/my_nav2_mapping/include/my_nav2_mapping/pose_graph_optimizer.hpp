#ifndef MY_NAV2_MAPPING__POSE_GRAPH_OPTIMIZER_HPP_
#define MY_NAV2_MAPPING__POSE_GRAPH_OPTIMIZER_HPP_

#include <cstddef>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace my_nav2_mapping
{

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

// 6-DoF SE(3) 切空间映射，向量顺序为 [rho(3); phi(3)]（平移在前，旋转向量在后）。
Eigen::Isometry3d expSE3(const Vector6d & xi);
Vector6d logSE3(const Eigen::Isometry3d & pose);
Matrix6d adjointSE3(const Eigen::Isometry3d & pose);
Matrix6d invRightJacobianSE3(const Vector6d & xi);

struct PoseGraphEdge
{
  size_t from{0};
  size_t to{0};
  // 相对测量 Z_from_to ≈ T_from^{-1} * T_to
  Eigen::Isometry3d measurement{Eigen::Isometry3d::Identity()};
  Matrix6d information{Matrix6d::Identity()};
  bool robust{false};
};

struct PoseGraphOptions
{
  int max_iterations{25};
  double initial_lambda{1e-4};
  double convergence_step{1e-5};
  // Huber 鲁棒核阈值（作用于加权马氏残差 sqrt(e^T * Info * e)），抑制偶发误回环
  double huber_delta{2.0};
  // Multipliers of information (inverse variance) when constructing loop edges.
  // Unit scales preserve the original graph for other datasets/frontends.
  double loop_translation_scale{1.0};
  double loop_yaw_scale{1.0};
};

struct PoseGraphResult
{
  bool converged{false};
  int iterations{0};
  double initial_cost{0.0};
  double final_cost{0.0};
  double max_pose_correction_m{0.0};
};

// 基于 SE(3) 右扰动 + Eigen SimplicialLDLT 稀疏求解的 6-DoF Levenberg-Marquardt 位姿图优化器。
// 固定节点 0 作为全局参考基准，支持对回环边启用 Huber IRLS 鲁棒核。
class PoseGraphOptimizer
{
public:
  static PoseGraphResult optimize(
    std::vector<Eigen::Isometry3d> & poses,
    const std::vector<PoseGraphEdge> & edges,
    const PoseGraphOptions & options = PoseGraphOptions{});
};

}  // namespace my_nav2_mapping
#endif  // MY_NAV2_MAPPING__POSE_GRAPH_OPTIMIZER_HPP_
