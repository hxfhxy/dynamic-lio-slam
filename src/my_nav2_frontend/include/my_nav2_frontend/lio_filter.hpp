#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

namespace my_nav2_frontend
{

// W = first lidar frame. R_WI uses a right perturbation in IMU coordinates.
// The 15 error coordinates are [dp_W, dtheta_I, dv_W, dbg_I, dba_I].
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat15 = Eigen::Matrix<double, 15, 15>;
using Pose = Eigen::Isometry3d;

struct ImuSample
{
  int64_t ns;
  Vec3 gyro;
  Vec3 accel;
};

struct LioConfig
{
  int init_samples{150};
  bool moving_initialization{false};
  double initial_velocity_sigma{3.0};
  int iterations{5};
  int min_planes{50};
  int threads{4};
  double gyro_noise{0.004};
  double accel_noise{0.10};
  double gyro_walk{0.0001};
  double accel_walk{0.003};
  double plane_sigma{0.08};
  double neighbor_radius{1.2};
  double max_residual{0.25};
  double plane_min_tangent_variance{0.0025};
  double plane_max_eigen_ratio{0.10};
  double plane_max_normal_variance{0.0036};
  double plane_max_leverage{4.0};
  // Lambertian 3D tangent-plane complementary intensity-gradient constraints.
  bool enable_complementary_intensity{true};
  double intensity_highpass_cell_size{0.75};
  double intensity_sigma{0.25};
  double intensity_min_r2{0.50};
  double intensity_min_grad{0.35};
  double intensity_max_grad{8.0};
  double intensity_max_residual{1.0};
  double intensity_comp_thresh{0.06};
  double intensity_weight_scale{1.0};
  double intensity_max_stiffness_ratio{0.25};
};

struct InertialState
{
  int64_t ns{0};
  Pose pose{Pose::Identity()};
  Vec3 velocity{Vec3::Zero()};
  Vec3 bg{Vec3::Zero()};
  Vec3 ba{Vec3::Zero()};
  Mat15 covariance{Mat15::Identity()};
};

// Sum of individual weighted point-to-plane normal equations at one linearization.
struct PlaneSystem
{
  Mat6 information{Mat6::Zero()};
  Vec6 gradient{Vec6::Zero()};
  double squared_error{0};
  int count{0};
  void add(const Vec3 & point_imu, const Pose & world_imu, const Vec3 & normal,
    const Vec3 & center, double weight);
  void addPhotometric(const Vec3 & point_imu, const Pose & world_imu,
    const Vec3 & grad_world, double residual, double weight);
};

struct LinearizedStep
{
  PlaneSystem geom;
  PlaneSystem photo;
};

struct BodyEstimate
{
  Mat6 pose_cov;
  Vec6 twist;
  Mat6 twist_cov;
};

class LioFilter
{
public:
  explicit LioFilter(const LioConfig & config);
  bool addImu(const ImuSample & sample);
  bool covered(int64_t ns) const {return !samples_.empty() && samples_.back().ns >= ns;}
  // Only commit after the frontend accepts the entire frame, including its motion gates.
  bool predict(int64_t ns, const Pose & imu_lidar);
  bool recovering() const {return recovering_;}
  // Build a nominal trajectory covering the entire scan around the predicted
  // reference. Requires measured IMU samples bracketing both ends.
  bool prepareDeskew(int64_t begin_ns, int64_t end_ns);
  bool update(const std::function<PlaneSystem(const Pose &)> & linearize);
  bool update(const std::function<LinearizedStep(const Pose &)> & linearize);
  void commit();
  Pose lidarPose() const {return trial_.pose * imu_lidar_;}
  std::optional<Pose> relativeLidarPose(int64_t point_ns) const;
  BodyEstimate bodyEstimate(const Pose & world_to_odom, const Pose & imu_body) const;
  const InertialState & state() const {return accepted_;}
  const Vec3 & gravity() const {return gravity_;}
  const PlaneSystem & lastPlanes() const {return last_planes_;}
  const PlaneSystem & lastPhoto() const {return last_photo_;}
  double lastGeomRatio() const {return last_geom_ratio_;}
  double lastTotalRatio() const {return last_total_ratio_;}
  bool initialized() const {return initialized_;}

private:
  bool initialize(int64_t ns);
  bool recoveryPrior(int64_t ns);
  void propagate(const ImuSample & a, const ImuSample & b);
  LioConfig config_;
  std::deque<ImuSample> samples_;
  struct Knot {int64_t ns; Pose pose;};
  std::vector<Knot> history_;
  InertialState accepted_, trial_;
  bool initialized_{false};
  bool recovering_{false};
  Vec3 gravity_{Vec3::Zero()};
  Pose imu_lidar_{Pose::Identity()};
  Pose inv_ref_lidar_{Pose::Identity()};
  bool deskew_ready_{false};
  PlaneSystem last_planes_;
  PlaneSystem last_photo_;
  double last_geom_ratio_{1.0};
  double last_total_ratio_{1.0};
  Vec3 rate_{Vec3::Zero()};
  double sample_dt_{0.01};
};

}  // namespace my_nav2_frontend
