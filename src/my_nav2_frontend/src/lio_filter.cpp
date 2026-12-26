#include "my_nav2_frontend/lio_filter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

namespace my_nav2_frontend
{
namespace
{
Mat3 skew(const Vec3 & v)
{
  Mat3 a;
  a << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return a;
}

Mat3 expSO3(const Vec3 & v)
{
  const double angle = v.norm();
  if (angle < 1e-12) {return Mat3::Identity();}
  return Eigen::AngleAxisd(angle, v / angle).toRotationMatrix();
}

Mat3 rightJacobian(const Vec3 & v)
{
  const double t = v.norm();
  const Mat3 a = skew(v);
  if (t < 1e-5) {return Mat3::Identity() - 0.5 * a + a * a / 6.0;}
  return Mat3::Identity() - (1.0 - std::cos(t)) / (t*t) * a +
         (t - std::sin(t)) / (t*t*t) * a * a;
}

ImuSample interpolate(const ImuSample & a, const ImuSample & b, int64_t ns)
{
  const double s = double(ns - a.ns) / double(b.ns - a.ns);
  return {ns, (1-s)*a.gyro + s*b.gyro, (1-s)*a.accel + s*b.accel};
}

double square(double x) {return x*x;}

struct MidpointStep
{
  double dt;
  Vec3 phi;
  Vec3 force;
  Mat3 half;
  Mat3 mid;
  Mat3 rotation;
};

// Signed dt makes backward reconstruction exactly the inverse of this
// midpoint model. Only predict() propagates filter covariance forward.
MidpointStep integrateNominal(
  InertialState & state, const ImuSample & a, const ImuSample & b, const Vec3 & gravity)
{
  const double dt = (b.ns - a.ns) * 1e-9;
  const Vec3 phi = (0.5 * (a.gyro + b.gyro) - state.bg) * dt;
  const Vec3 force = 0.5 * (a.accel + b.accel) - state.ba;
  const Mat3 half = expSO3(phi * 0.5);
  const Mat3 mid = state.pose.linear() * half;
  const Mat3 rotation = half * half;
  const Vec3 acceleration = mid * force + gravity;
  state.pose.translation() += (state.velocity + 0.5 * dt * acceleration) * dt;
  state.velocity += dt * acceleration;
  state.pose.linear() = (state.pose.linear() * rotation).eval();
  state.ns = b.ns;
  return {dt, phi, force, half, mid, rotation};
}

Mat3 translationSchur(const Mat6 & H)
{
  const Mat3 Hpp = H.topLeftCorner<3, 3>();
  const Mat3 Hpr = H.topRightCorner<3, 3>();
  const Mat3 Hrr = H.bottomRightCorner<3, 3>() + Mat3::Identity() * 1e-9;
  Mat3 S = Hpp - Hpr * Hrr.ldlt().solve(Hpr.transpose());
  return 0.5 * (S + S.transpose());
}
}  // namespace

LioFilter::LioFilter(const LioConfig & config) : config_(config)
{
  if (config.init_samples < 10 || config.iterations < 1 || config.min_planes < 6 ||
    config.threads < 1)
  {
    throw std::invalid_argument("Invalid IESKF initialization or iteration settings");
  }
  for (double x : {config.gyro_noise, config.accel_noise, config.gyro_walk,
    config.accel_walk, config.plane_sigma, config.neighbor_radius, config.max_residual,
    config.initial_velocity_sigma, config.plane_min_tangent_variance,
    config.plane_max_eigen_ratio, config.plane_max_normal_variance,
    config.plane_max_leverage})
  {
    if (!std::isfinite(x) || x <= 0) {
      throw std::invalid_argument("IESKF noise densities and thresholds must be positive");
    }
  }
  if (config.plane_max_eigen_ratio > 1.0) {
    throw std::invalid_argument("IESKF plane eigenvalue ratio must not exceed one");
  }
  for (double x : {config.intensity_highpass_cell_size, config.intensity_sigma,
    config.intensity_min_grad, config.intensity_max_grad, config.intensity_max_residual,
    config.intensity_comp_thresh, config.intensity_max_stiffness_ratio})
  {
    if (!std::isfinite(x) || x <= 0) {
      throw std::invalid_argument("IESKF complementary intensity parameters must be positive");
    }
  }
  if (!std::isfinite(config.intensity_min_r2) || config.intensity_min_r2 < 0.0 ||
    config.intensity_min_r2 >= 1.0 ||
    config.intensity_max_grad < config.intensity_min_grad ||
    config.intensity_comp_thresh > 1.0 ||
    !std::isfinite(config.intensity_weight_scale) || config.intensity_weight_scale < 0.0)
  {
    throw std::invalid_argument("Invalid IESKF complementary intensity bounds");
  }
}

bool LioFilter::addImu(const ImuSample & s)
{
  if ((!samples_.empty() && s.ns <= samples_.back().ns) ||
    !s.gyro.allFinite() || !s.accel.allFinite())
  {
    return false;
  }
  samples_.push_back(s);
  while (samples_.size() > static_cast<size_t>(config_.init_samples) + 1000) {
    samples_.pop_front();
  }
  return true;
}

bool LioFilter::initialize(int64_t ns)
{
  auto end = std::upper_bound(samples_.begin(), samples_.end(), ns,
    [](int64_t t, const ImuSample & s) {return t < s.ns;});
  if (end - samples_.begin() < config_.init_samples) {return false;}
  auto first = end - config_.init_samples;
  Vec3 w = Vec3::Zero(), a = Vec3::Zero();
  for (auto i = first; i != end; ++i) {
    if (i != first && i->ns - (i-1)->ns > 50000000) {return false;}
    w += i->gyro;
    a += i->accel;
  }
  w /= config_.init_samples;
  a /= config_.init_samples;
  double w2 = 0, a2 = 0;
  for (auto i = first; i != end; ++i) {
    w2 += (i->gyro - w).squaredNorm();
    a2 += (i->accel - a).squaredNorm();
  }
  const bool stationary = w.norm() <= 0.05 &&
    w2 <= config_.init_samples * square(0.025) &&
    a2 <= config_.init_samples * square(0.45);
  if ((!config_.moving_initialization && !stationary) ||
    a.norm() < 8.0 || a.norm() > 11.5 ||
    (config_.moving_initialization && a2 > config_.init_samples * square(1.5)) ||
    ns - (end-1)->ns > 50000000)
  {
    return false;
  }

  trial_ = InertialState{};
  trial_.ns = ns;
  trial_.pose = imu_lidar_.inverse();
  // A moving platform's mean angular rate and specific force include genuine
  // motion. Do not interpret either as a measured IMU bias in moving mode.
  const Vec3 up = 9.81 * a.normalized();
  gravity_ = -trial_.pose.linear() * up;
  if (!config_.moving_initialization) {
    trial_.bg = w;
    trial_.ba = a - up;
  }
  rate_ = w;
  sample_dt_ = (end[-1].ns - first->ns) * 1e-9 / (config_.init_samples - 1);
  trial_.covariance.diagonal() <<
    Vec3::Constant(square(0.001)), Vec3::Constant(square(0.001)),
    Vec3::Constant(square(config_.moving_initialization ? config_.initial_velocity_sigma : 0.05)),
    Vec3::Constant(square(0.005)),
    Vec3::Constant(square(config_.moving_initialization ? 0.5 : 0.2));
  return true;
}

void LioFilter::propagate(const ImuSample & a, const ImuSample & b)
{
  const auto [dt, phi, f, half, mid, rot] = integrateNominal(trial_, a, b, gravity_);
  rate_ = b.gyro;

  // Midpoint discretization, right attitude error. Noise densities are continuous-time.
  Mat15 F = Mat15::Identity();
  F.block<3,3>(3,3) = rot.transpose();
  F.block<3,3>(3,9) = -rightJacobian(phi) * dt;
  F.block<3,3>(6,3) = -mid * skew(f) * half.transpose() * dt;
  F.block<3,3>(6,9) = mid * skew(f) * rightJacobian(phi * 0.5) * (0.5 * dt * dt);
  F.block<3,3>(6,12) = -mid * dt;
  F.block<3,3>(0,6) = Mat3::Identity() * dt;
  for (int i : {3, 9, 12}) {F.block<3,3>(0,i) = 0.5 * dt * F.block<3,3>(6,i);}
  Mat15 Q = Mat15::Zero();
  Q.diagonal().segment<3>(3).setConstant(square(config_.gyro_noise) * dt);
  Q.diagonal().segment<3>(6).setConstant(square(config_.accel_noise) * dt);
  Q.diagonal().segment<3>(9).setConstant(square(config_.gyro_walk) * dt);
  Q.diagonal().segment<3>(12).setConstant(square(config_.accel_walk) * dt);
  Q.block<3,3>(0,0) = Q.block<3,3>(6,6) * (dt * dt / 3.0);
  Q.block<3,3>(0,6) = Q.block<3,3>(6,6) * (dt * 0.5);
  Q.block<3,3>(6,0) = Q.block<3,3>(0,6);
  trial_.covariance = F * trial_.covariance * F.transpose() + Q;
}

bool LioFilter::recoveryPrior(int64_t ns)
{
  // Require a fresh contiguous IMU tail. Never integrate across a long gap
  // or treat the first returning sample as a stationary initialization.
  const auto end = std::lower_bound(samples_.begin(), samples_.end(), ns,
    [](const ImuSample & s, int64_t t) {return s.ns < t;});
  if (end == samples_.end() || end == samples_.begin()) {return false;}
  for (auto it = end; it->ns > ns - 50000000; --it) {
    if (it == samples_.begin() || it->ns - (it-1)->ns > 50000000) {return false;}
  }
  trial_ = accepted_;
  trial_.ns = ns;
  const double dt = (ns - accepted_.ns) * 1e-9;
  // Bounded seed in the SAME local frame. Only a successful plane update
  // and the frontend motion gates can commit this provisional state.
  trial_.pose.translation() += trial_.velocity * std::min(dt, 0.5);
  rate_ = interpolate(*(end-1), *end, ns).gyro;
  sample_dt_ = (end->ns - (end-1)->ns) * 1e-9;
  // Discard stale motion/bias correlations, retain learned biases and gravity.
  trial_.covariance.setZero();
  trial_.covariance.bottomRightCorner<6,6>() = accepted_.covariance.bottomRightCorner<6,6>();
  trial_.covariance.diagonal().segment<3>(9).array() += square(config_.gyro_walk) * dt;
  trial_.covariance.diagonal().tail<3>().array() += square(config_.accel_walk) * dt;
  trial_.covariance.diagonal().head<3>().setConstant(square(0.5));
  trial_.covariance.diagonal().segment<3>(3).setConstant(square(0.2));
  trial_.covariance.diagonal().segment<3>(6).setConstant(square(config_.initial_velocity_sigma));
  recovering_ = true;
  return true;
}

bool LioFilter::predict(int64_t ns, const Pose & imu_lidar)
{
  history_.clear();
  deskew_ready_ = false;
  recovering_ = false;
  if (!covered(ns) || !imu_lidar.matrix().allFinite()) {return false;}
  imu_lidar_ = imu_lidar;
  if (!initialized_) {return initialize(ns);}
  trial_ = accepted_;
  if (ns <= trial_.ns) {return false;}
  if (samples_.front().ns > trial_.ns) {return recoveryPrior(ns);}
  for (size_t k = 1; k < samples_.size() && trial_.ns < ns; ++k) {
    const auto & a = samples_[k-1];
    const auto & b = samples_[k];
    if (b.ns <= trial_.ns) {continue;}
    // A scan ending inside a dropout must wait for the next complete scan.
    // Only bridge a short gap with measured endpoints, and deweight the IMU
    // prior by allowing extra uncertainty in acceleration and angular rate.
    const auto gap = b.ns - a.ns;
    if (gap > 200000000) {return recoveryPrior(ns);}
    if (gap > 50000000 && ns <= b.ns) {return false;}
    sample_dt_ = gap * 1e-9;
    propagate(interpolate(a, b, trial_.ns), interpolate(a, b, std::min(ns, b.ns)));
    if (gap > 50000000) {
      const double dt = sample_dt_;
      trial_.covariance.diagonal().segment<3>(0).array() += square(0.5 * dt * dt);
      trial_.covariance.diagonal().segment<3>(3).array() += square(0.2 * dt);
      trial_.covariance.diagonal().segment<3>(6).array() += square(dt);
    }
  }
  return trial_.ns == ns && trial_.pose.matrix().allFinite() && trial_.covariance.allFinite();
}

bool LioFilter::prepareDeskew(int64_t begin_ns, int64_t end_ns)
{
  history_.clear();
  deskew_ready_ = false;
  const int64_t reference_ns = trial_.ns;
  constexpr int64_t max_gap_ns = 50000000;
  if (begin_ns > reference_ns || end_ns < reference_ns || samples_.empty() ||
    begin_ns < samples_.front().ns || end_ns > samples_.back().ns)
  {
    return false;
  }
  const auto sampleAt = [&](int64_t ns) -> std::optional<ImuSample> {
      auto next = std::lower_bound(samples_.begin(), samples_.end(), ns,
        [](const ImuSample & sample, int64_t t) {return sample.ns < t;});
      if (next == samples_.end()) {return std::nullopt;}
      if (next->ns == ns) {return *next;}
      if (next == samples_.begin() || next->ns - (next-1)->ns > max_gap_ns) {
        return std::nullopt;
      }
      return interpolate(*(next-1), *next, ns);
    };
  const auto first = sampleAt(begin_ns);
  const auto reference = sampleAt(reference_ns);
  const auto last = sampleAt(end_ns);
  if (!first || !reference || !last) {return false;}
  std::vector<ImuSample> scan_samples{*first};
  for (const auto & sample : samples_) {
    if (sample.ns > begin_ns && sample.ns < reference_ns) {
      scan_samples.push_back(sample);
    }
  }
  if (reference_ns > begin_ns) {scan_samples.push_back(*reference);}
  const size_t reference_index = scan_samples.size() - 1;
  for (const auto & sample : samples_) {
    if (sample.ns > reference_ns && sample.ns < end_ns) {
      scan_samples.push_back(sample);
    }
  }
  if (end_ns > reference_ns) {scan_samples.push_back(*last);}
  for (size_t i = 1; i < scan_samples.size(); ++i) {
    if (scan_samples[i].ns - scan_samples[i-1].ns > max_gap_ns) {return false;}
  }
  history_.resize(scan_samples.size());
  history_[reference_index] = {reference_ns, trial_.pose};
  InertialState state = trial_;
  for (size_t i = reference_index; i > 0; --i) {
    integrateNominal(state, scan_samples[i], scan_samples[i-1], gravity_);
    history_[i-1] = {state.ns, state.pose};
  }
  state = trial_;
  for (size_t i = reference_index + 1; i < scan_samples.size(); ++i) {
    integrateNominal(state, scan_samples[i-1], scan_samples[i], gravity_);
    history_[i] = {state.ns, state.pose};
  }
  inv_ref_lidar_ = (history_[reference_index].pose * imu_lidar_).inverse();
  deskew_ready_ = true;
  return true;
}

std::optional<Pose> LioFilter::relativeLidarPose(int64_t ns) const
{
  // Do not silently substitute the first pose or identity for unobserved time.
  if (!deskew_ready_ || history_.empty() || ns < history_.front().ns || ns > history_.back().ns) {
    return std::nullopt;
  }
  auto it = std::lower_bound(history_.begin(), history_.end(), ns,
    [](const Knot & k, int64_t t) {return k.ns < t;});
  if (it == history_.end()) {return std::nullopt;}
  Pose pose = it->pose;
  if (it != history_.begin()) {
    const auto & a = *(it-1);
    const double s = double(ns - a.ns) / double(it->ns - a.ns);
    pose.translation() = (1-s)*a.pose.translation() + s*it->pose.translation();
    pose.linear() = Eigen::Quaterniond(a.pose.linear()).slerp(
      s, Eigen::Quaterniond(it->pose.linear())).toRotationMatrix();
  }
  // The trajectory caches its own inverse reference pose; the trial can subsequently
  // be corrected by the measurement update without changing this transform.
  return inv_ref_lidar_ * pose * imu_lidar_;
}

void LioFilter::commit()
{
  accepted_ = trial_;
  initialized_ = true;
  // A scan can overlap the previous reference. Retain a bracketing sample
  // before the permitted 250 ms scan-time window for the next deskew.
  constexpr int64_t retain_ns = 300000000;
  while (samples_.size() > 1 && samples_[1].ns <= accepted_.ns - retain_ns) {
    samples_.pop_front();
  }
}

void PlaneSystem::add(
  const Vec3 & point_imu, const Pose & world_imu, const Vec3 & normal,
  const Vec3 & center, double weight)
{
  const double residual = normal.dot(world_imu * point_imu - center);
  Vec6 h;
  h << normal, point_imu.cross(world_imu.linear().transpose() * normal);
  information.noalias() += (weight * h) * h.transpose();
  gradient.noalias() += (weight * residual) * h;
  squared_error += residual * residual;
  ++count;
}

void PlaneSystem::addPhotometric(
  const Vec3 & point_imu, const Pose & world_imu,
  const Vec3 & grad_world, double residual, double weight)
{
  Vec6 h;
  h << grad_world, point_imu.cross(world_imu.linear().transpose() * grad_world);
  information.noalias() += (weight * h) * h.transpose();
  gradient.noalias() += (weight * residual) * h;
  squared_error += residual * residual;
  ++count;
}

bool LioFilter::update(const std::function<PlaneSystem(const Pose &)> & linearize)
{
  return update([&](const Pose & pose) {
      return LinearizedStep{linearize(pose), PlaneSystem{}};
    });
}

bool LioFilter::update(const std::function<LinearizedStep(const Pose &)> & linearize)
{
  // All iterations use the SAME predicted prior. Only the final linearization
  // contributes information to the posterior, even when correspondences change.
  const InertialState prior = trial_;
  Eigen::LDLT<Mat15> solver(prior.covariance);
  if (solver.info() != Eigen::Success || solver.vectorD().minCoeff() <= 0) {return false;}
  const Mat15 prior_info = solver.solve(Mat15::Identity());
  Eigen::Matrix<double, 15, 1> dx = Eigen::Matrix<double, 15, 1>::Zero();
  Pose pose = prior.pose;
  double geom_ratio = 1.0;
  double total_ratio = 1.0;
  for (int iter = 0; iter < config_.iterations; ++iter) {
    const LinearizedStep step_obs = linearize(pose);
    last_planes_ = step_obs.geom;
    last_photo_ = step_obs.photo;
    if (last_planes_.count < config_.min_planes || !last_planes_.information.allFinite() ||
      !last_planes_.gradient.allFinite()) {return false;}

    Mat6 H_comb = last_planes_.information;
    Vec6 g_comb = last_planes_.gradient;
    const Mat3 S_geom = translationSchur(last_planes_.information);
    Eigen::SelfAdjointEigenSolver<Mat3> eig(S_geom);
    if (eig.info() == Eigen::Success && eig.eigenvalues()[2] > 1e-12) {
      const auto & ev = eig.eigenvalues();
      geom_ratio = std::max(0.0, ev[0]) / ev[2];
      total_ratio = geom_ratio;
      if (config_.enable_complementary_intensity && config_.intensity_weight_scale > 0.0 &&
        last_photo_.count > 0 && last_photo_.information.allFinite() &&
        last_photo_.gradient.allFinite())
      {
        // Separate orthonormal subspace projection (P^2 = P) from scalar confidence
        // weights (alpha = (1 - r/thresh)^2) via nested-subspace Abel summation.
        // Because ev[0] <= ev[1] <= ev[2], alpha[0] >= alpha[1] >= alpha[2] = 0.
        // Applying the same scalar weight to both P H P and P g guarantees symmetric
        // PSD information and oscillation-free Gauss-Newton convergence for every alpha.
        const double thresh = config_.intensity_comp_thresh;
        std::array<double, 2> alpha{0.0, 0.0};
        for (int m = 0; m < 2; ++m) {
          const double r = std::max(0.0, ev[m]) / ev[2];
          if (r < thresh) {
            const double u = 1.0 - r / thresh;
            alpha[m] = u * u;
          }
        }
        const double w1 = config_.intensity_weight_scale * std::max(0.0, alpha[0] - alpha[1]);
        const double w2 = config_.intensity_weight_scale * alpha[1];
        if (w1 > 1e-9 || w2 > 1e-9) {
          const Vec3 v0 = eig.eigenvectors().col(0);
          const Mat3 P1 = v0 * v0.transpose();
          const Mat3 Hpp_photo = last_photo_.information.topLeftCorner<3, 3>();
          const Vec3 gp_photo = last_photo_.gradient.head<3>();
          if (w1 > 1e-9) {
            H_comb.topLeftCorner<3, 3>().noalias() += w1 * (P1 * Hpp_photo * P1);
            g_comb.head<3>().noalias() += w1 * (P1 * gp_photo);
          }
          if (w2 > 1e-9) {
            const Vec3 v1 = eig.eigenvectors().col(1);
            const Mat3 P2 = P1 + v1 * v1.transpose();
            H_comb.topLeftCorner<3, 3>().noalias() += w2 * (P2 * Hpp_photo * P2);
            g_comb.head<3>().noalias() += w2 * (P2 * gp_photo);
          }
          const Mat3 S_tot = translationSchur(H_comb);
          Eigen::SelfAdjointEigenSolver<Mat3> teig(S_tot);
          if (teig.info() == Eigen::Success && teig.eigenvalues()[2] > 1e-12) {
            total_ratio = std::max(0.0, teig.eigenvalues()[0]) / teig.eigenvalues()[2];
          }
        }
      }
    }

    // Pull the local Jacobian back to the tangent chart of the prior.
    Mat6 J = Mat6::Identity();
    J.bottomRightCorner<3,3>() = rightJacobian(dx.segment<3>(3));
    Mat15 info = prior_info;
    info.topLeftCorner<6,6>() += J.transpose() * H_comb * J;
    Eigen::Matrix<double, 15, 1> rhs = -prior_info * dx;
    rhs.head<6>() -= J.transpose() * g_comb;
    solver.compute(info);
    if (solver.info() != Eigen::Success || solver.vectorD().minCoeff() <= 0) {return false;}
    const Eigen::Matrix<double, 15, 1> step = solver.solve(rhs);
    if (!step.allFinite()) {return false;}
    dx += step;
    pose.translation() = prior.pose.translation() + dx.head<3>();
    pose.linear() = prior.pose.linear() * expSO3(dx.segment<3>(3));
    if (step.head<3>().norm() < 1e-4 && step.segment<3>(3).norm() < 1e-5) {break;}
  }
  Mat15 reset = Mat15::Identity();
  reset.block<3,3>(3,3) = rightJacobian(dx.segment<3>(3));
  const Mat15 posterior = reset * solver.solve(Mat15::Identity()) * reset.transpose();
  if (!posterior.allFinite()) {return false;}
  trial_.pose = pose;
  trial_.velocity += dx.segment<3>(6);
  trial_.bg += dx.segment<3>(9);
  trial_.ba += dx.tail<3>();
  trial_.covariance = (posterior + posterior.transpose()) * 0.5;
  last_geom_ratio_ = geom_ratio;
  last_total_ratio_ = total_ratio;
  return true;
}

BodyEstimate LioFilter::bodyEstimate(const Pose & world_to_odom, const Pose & imu_body) const
{
  const Mat3 R = accepted_.pose.linear();
  const Mat3 B = imu_body.linear().transpose();
  const Vec3 lever = imu_body.translation();
  const Vec3 omega = rate_ - accepted_.bg;
  const Vec3 v = R.transpose() * accepted_.velocity;
  BodyEstimate out;
  out.twist << B * (v + omega.cross(lever)), B * omega;
  Mat6 A = Mat6::Zero();
  A.topLeftCorner<3,3>() = world_to_odom.linear();
  A.bottomRightCorner<3,3>() = world_to_odom.linear() * R;
  A.topRightCorner<3,3>() = -world_to_odom.linear() * R * skew(lever);
  out.pose_cov = A * accepted_.covariance.topLeftCorner<6,6>() * A.transpose();
  Eigen::Matrix<double, 6, 15> H = Eigen::Matrix<double, 6, 15>::Zero();
  H.block<3,3>(0,3) = B * skew(v);
  H.block<3,3>(0,6) = B * R.transpose();
  H.block<3,3>(0,9) = B * skew(lever);
  H.block<3,3>(3,9) = -B;
  out.twist_cov = H * accepted_.covariance * H.transpose();
  const double dt = std::max(sample_dt_, 1e-3);
  out.twist_cov += H.middleCols<3>(9) * H.middleCols<3>(9).transpose() *
    (square(config_.gyro_noise) / dt);
  return out;
}

}  // namespace my_nav2_frontend
