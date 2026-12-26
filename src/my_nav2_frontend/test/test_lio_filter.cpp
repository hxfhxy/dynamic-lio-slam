#include <cmath>
#include <limits>
#include <tuple>

#include <Eigen/Cholesky>
#include <gtest/gtest.h>
#include "my_nav2_frontend/plane_matcher.hpp"

namespace my_nav2_frontend
{
namespace
{
constexpr int64_t ms = 1000000;
const Vec3 stationary(0, 0, 10.11);
const Vec3 bias(0.001, -0.002, 0.003);

LioConfig config()
{
  LioConfig c;
  c.init_samples = 20;
  c.threads = 2;
  return c;
}

void start(LioFilter & f, const Pose & extrinsic = Pose::Identity())
{
  for (int i = 0; i <= 20; ++i) {
    ASSERT_TRUE(f.addImu({10*i*ms, bias, stationary}));
  }
  ASSERT_TRUE(f.predict(200*ms, extrinsic));
  ASSERT_TRUE(f.lidarPose().matrix().isApprox(Pose::Identity().matrix(), 1e-10));
  f.commit();
}

TEST(LioFilter, StationaryInitializationInterpolationAndTimestampGuards)
{
  LioFilter f(config());
  EXPECT_FALSE(f.predict(0, Pose::Identity()));
  EXPECT_FALSE(f.addImu({0, bias, Vec3::Constant(std::numeric_limits<double>::quiet_NaN())}));
  start(f);
  EXPECT_FALSE(f.addImu({199*ms, bias, stationary}));
  EXPECT_FALSE(f.addImu({200*ms, bias, stationary}));
  EXPECT_FALSE(f.predict(211*ms, Pose::Identity()));
  EXPECT_TRUE(f.state().bg.isApprox(bias));
  EXPECT_NEAR(f.state().ba.z(), 0.30, 1e-10);
  for (int i = 21; i <= 30; ++i) {
    ASSERT_TRUE(f.addImu({10*i*ms, bias, stationary}));
  }
  ASSERT_TRUE(f.predict(255*ms, Pose::Identity()));
  f.commit();
  ASSERT_TRUE(f.predict(300*ms, Pose::Identity()));
  f.commit();
  EXPECT_NEAR(f.state().velocity.norm(), 0.0, 1e-10);
  EXPECT_LT(f.lidarPose().translation().norm(), 1e-10);
  ASSERT_TRUE(f.addImu({401*ms, bias, stationary}));
  EXPECT_FALSE(f.predict(401*ms, Pose::Identity()));
  EXPECT_EQ(f.state().ns, 300*ms);
  ASSERT_TRUE(f.addImu({411*ms, bias, stationary}));
  ASSERT_TRUE(f.predict(411*ms, Pose::Identity()));
  f.commit();
  EXPECT_LT(f.state().velocity.norm(), 1e-10);
  ASSERT_TRUE(f.addImu({700*ms, bias, stationary}));
  EXPECT_FALSE(f.predict(700*ms, Pose::Identity()));
  EXPECT_EQ(f.state().ns, 411*ms);
}

TEST(LioFilter, LongGapAndEvictedHistoryRequireFreshSamplesAndLidarAcceptance)
{
  for (int gap_ms : {250, 12000}) {
    LioFilter f(config());
    Pose extrinsic = Pose::Identity();
    extrinsic.translation() = Vec3(.3, -.2, .1);
    start(f, extrinsic);
    const int resume = 200 + gap_ms;
    for (int t = resume; t <= resume + 120; t += 10) {
      ASSERT_TRUE(f.addImu({t*ms, bias, stationary}));
    }
    ASSERT_FALSE(f.predict((resume + 40)*ms, extrinsic));
    ASSERT_TRUE(f.predict((resume + 60)*ms, extrinsic));
    ASSERT_TRUE(f.recovering());
    EXPECT_FALSE(f.prepareDeskew((resume - 10)*ms, (resume + 60)*ms));
    EXPECT_FALSE(f.update([](const Pose &) {return PlaneSystem{};}));
    EXPECT_EQ(f.state().ns, 200*ms);
    ASSERT_TRUE(f.predict((resume + 100)*ms, extrinsic));
    ASSERT_TRUE(f.prepareDeskew(resume*ms, (resume + 110)*ms));
    ASSERT_TRUE(f.update([&](const Pose & pose) {
      PlaneSystem sys;
      for (int i = 0; i < 100; ++i) {
        sys.add(Vec3::Zero(), pose, Vec3::UnitX(), Vec3(-.26, 0, 0), 1000);
      }
      return sys;
    }));
    f.commit();
    EXPECT_TRUE(f.state().bg.isApprox(bias));
    EXPECT_NEAR(f.lidarPose().translation().x(), .04, 1e-4);
    EXPECT_EQ(f.state().covariance.llt().info(), Eigen::Success);
    ASSERT_TRUE(f.predict((resume + 120)*ms, extrinsic));
    EXPECT_FALSE(f.recovering());
    EXPECT_NEAR(f.lidarPose().translation().x(), .04, 1e-4);
  }
}

TEST(LioFilter, MovingStartRejected)
{
  LioFilter f(config());
  for (int i = 0; i <= 20; ++i) {
    f.addImu({10*i*ms, Vec3(0, 0, 0.4), stationary});
  }
  EXPECT_FALSE(f.predict(200*ms, Pose::Identity()));
  EXPECT_FALSE(f.initialized());
}

TEST(LioFilter, ImuHistoryCanRollPastLastCommittedScan)
{
  LioFilter f(config());
  start(f);
  for (int t = 210; t <= 12200; t += 10) {
    ASSERT_TRUE(f.addImu({t*ms, bias, stationary}));
  }
  ASSERT_TRUE(f.predict(12200*ms, Pose::Identity()));
  EXPECT_TRUE(f.recovering());
  EXPECT_EQ(f.state().ns, 200*ms);
  EXPECT_TRUE(f.prepareDeskew(12100*ms, 12200*ms));
}

TEST(LioFilter, MovingInitializationLearnsVelocityFromPlaneResiduals)
{
  auto c = config();
  c.moving_initialization = true;
  c.initial_velocity_sigma = 3.0;
  LioFilter f(c);
  const Vec3 turning(0, 0, 0.10);
  const Vec3 specific_force(0, 0, 9.81);
  for (int i = 0; i <= 30; ++i) {
    ASSERT_TRUE(f.addImu({10*i*ms, turning, specific_force}));
  }
  ASSERT_TRUE(f.predict(200*ms, Pose::Identity()));
  f.commit();
  // The vehicle's genuine angular velocity must not become a gyro bias.
  EXPECT_LT(f.state().bg.norm(), 1e-12);
  EXPECT_NEAR(f.state().covariance(6,6), 9.0, 1e-12);
  ASSERT_TRUE(f.predict(300*ms, Pose::Identity()));
  EXPECT_NEAR(Eigen::AngleAxisd(f.lidarPose().rotation()).angle(), 0.010, 1e-10);
  ASSERT_TRUE(f.update([](const Pose & pose) {
    PlaneSystem sys;
    for (int i = 0; i < 100; ++i) {
      sys.add(Vec3::Zero(), pose, Vec3::UnitX(), Vec3(0.09, 0, 0), 1000.0);
    }
    return sys;
  }));
  f.commit();
  EXPECT_NEAR(f.state().pose.translation().x(), 0.09, 0.001);
  EXPECT_GT(f.state().velocity.x(), 0.8);
}

TEST(LioFilter, DeskewIncludesLeverArmAndTranslation)
{
  LioFilter f(config());
  Pose extrinsic = Pose::Identity();
  extrinsic.translation() = Vec3(0.4, 0.1, 0.3);
  extrinsic.linear() = Eigen::AngleAxisd(0.35, Vec3::UnitZ()).toRotationMatrix();
  start(f, extrinsic);
  for (int i = 21; i <= 31; ++i) {
    ASSERT_TRUE(f.addImu({10*i*ms, bias + Vec3::UnitZ(), stationary}));
  }
  ASSERT_TRUE(f.predict(300*ms, extrinsic));
  ASSERT_TRUE(f.prepareDeskew(200*ms, 305*ms));
  Pose turn = Pose::Identity();
  turn.linear() = Eigen::AngleAxisd(0.095, Vec3::UnitZ()).toRotationMatrix();
  const Pose expected = extrinsic.inverse() * turn * extrinsic;
  EXPECT_TRUE(f.lidarPose().matrix().isApprox(expected.matrix(), 1e-9));
  ASSERT_TRUE(f.relativeLidarPose(200*ms));
  EXPECT_TRUE(f.relativeLidarPose(200*ms)->matrix().isApprox(expected.inverse().matrix(), 1e-9));
  EXPECT_GT(f.relativeLidarPose(250*ms)->translation().norm(), 0.01);
  Pose future_turn = Pose::Identity();
  future_turn.linear() = Eigen::AngleAxisd(0.005, Vec3::UnitZ()).toRotationMatrix();
  ASSERT_TRUE(f.relativeLidarPose(305*ms));
  EXPECT_TRUE(f.relativeLidarPose(305*ms)->matrix().isApprox(
    (extrinsic.inverse()*future_turn*extrinsic).matrix(), 1e-9));
  EXPECT_FALSE(f.relativeLidarPose(306*ms));
  EXPECT_EQ(f.state().ns, 200*ms);
}

TEST(LioFilter, DeskewOverlappingScanAndFutureBounds)
{
  LioFilter f(config());
  start(f);
  for (int i = 21; i <= 35; ++i) {
    ASSERT_TRUE(f.addImu({10*i*ms, bias, stationary + Vec3::UnitX()}));
  }
  ASSERT_TRUE(f.predict(300*ms, Pose::Identity()));
  f.commit();
  ASSERT_TRUE(f.predict(350*ms, Pose::Identity()));
  const Pose reference = f.lidarPose();
  EXPECT_FALSE(f.prepareDeskew(270*ms, 355*ms));
  EXPECT_FALSE(f.relativeLidarPose(270*ms));
  ASSERT_TRUE(f.addImu({360*ms, bias, stationary + Vec3::UnitX()}));
  ASSERT_TRUE(f.prepareDeskew(270*ms, 355*ms));
  ASSERT_TRUE(f.relativeLidarPose(270*ms));
  ASSERT_TRUE(f.relativeLidarPose(355*ms));
  // From 210 ms the acceleration is 1 m/s^2 and velocity is 0.005 m/s.
  const auto displacement = [](double t) {return 0.005*t + 0.5*t*t;};
  EXPECT_NEAR(f.relativeLidarPose(270*ms)->translation().x(),
    displacement(0.06)-displacement(0.14), 1e-9);
  EXPECT_NEAR(f.relativeLidarPose(355*ms)->translation().x(),
    displacement(0.145)-displacement(0.14), 1e-6);
  EXPECT_TRUE(f.lidarPose().matrix().isApprox(reference.matrix(), 1e-12));
  EXPECT_FALSE(f.relativeLidarPose(269*ms));
  ASSERT_TRUE(f.addImu({450*ms, bias, stationary + Vec3::UnitX()}));
  EXPECT_FALSE(f.prepareDeskew(270*ms, 400*ms));
  EXPECT_FALSE(f.relativeLidarPose(350*ms));
}

TEST(LioFilter, AnalyticPlaneJacobianMatchesFiniteDifference)
{
  Pose pose = Pose::Identity();
  pose.linear() = Eigen::AngleAxisd(0.4, Vec3::UnitY()).toRotationMatrix();
  pose.translation() = Vec3(-1.0, 0.1, 0.6);
  const Vec3 q(1.3, -0.9, 0.8), center(-0.5, 0.32, 0.1);
  const Vec3 n = Vec3(0.2, 0.7, 0.9).normalized();
  PlaneSystem planes;
  planes.add(q, pose, n, center, 1.0);
  const double r = n.dot(pose*q - center);
  const double eps = 1e-7;
  for (int i = 0; i < 6; ++i) {
    Pose perturbed = pose;
    if (i < 3) {perturbed.translation()[i] += eps;}
    else {perturbed.rotate(Eigen::AngleAxisd(eps, Vec3::Unit(i-3)));}
    EXPECT_NEAR(planes.gradient[i], r * (n.dot(perturbed*q - center) - r) / eps, 1e-6);
  }
}

TEST(LioFilter, PosteriorDeskewUsesCorrectedVelocityWithoutReapplyingMeasurement)
{
  LioFilter f(config());
  start(f);
  for (int i = 21; i <= 41; ++i) {
    ASSERT_TRUE(f.addImu({10*i*ms, bias, stationary + Vec3::UnitX()}));
  }
  ASSERT_TRUE(f.predict(400*ms, Pose::Identity()));
  ASSERT_TRUE(f.prepareDeskew(300*ms, 405*ms));
  const auto prior_motion = f.relativeLidarPose(300*ms);
  ASSERT_TRUE(prior_motion);
  ASSERT_TRUE(f.update([](const Pose & pose) {
    PlaneSystem sys;
    for (int i = 0; i < 100; ++i) {
      sys.add(Vec3::Zero(), pose, Vec3::UnitX(), Vec3::Zero(), 1000.0);
    }
    return sys;
  }));
  const Pose corrected_pose = f.lidarPose();
  ASSERT_TRUE(f.prepareDeskew(300*ms, 405*ms));
  const auto corrected_motion = f.relativeLidarPose(300*ms);
  ASSERT_TRUE(corrected_motion);
  EXPECT_GT((corrected_motion->translation() - prior_motion->translation()).norm(), 0.001);
  EXPECT_TRUE(f.relativeLidarPose(400*ms)->matrix().isApprox(Pose::Identity().matrix(), 1e-10));
  EXPECT_TRUE(f.lidarPose().matrix().isApprox(corrected_pose.matrix(), 1e-10));
  // Deskew is a nominal trajectory query. Acceptance still occurs only once.
  EXPECT_EQ(f.state().ns, 200*ms);
  f.commit();
  EXPECT_EQ(f.state().ns, 400*ms);
}

TEST(LioFilter, OneScanOneInformationUpdateIncludingVelocityAndBias)
{
  auto run = [](int iterations) {
      auto c = config();
      c.iterations = iterations;
      LioFilter f(c);
      start(f);
      for (int i = 21; i <= 40; ++i) {
        f.addImu({10*i*ms, bias, stationary + Vec3::UnitX()});
      }
      EXPECT_TRUE(f.predict(400*ms, Pose::Identity()));
      EXPECT_NEAR(f.lidarPose().translation().x(), 0.019025, 1e-7);
      EXPECT_TRUE(f.update([](const Pose & pose) {
        PlaneSystem sys;
        for (int i = 0; i < 100; ++i) {
          sys.add(Vec3::Zero(), pose, Vec3::UnitX(), Vec3::Zero(), 1000.0);
        }
        return sys;
      }));
      f.commit();
      return InertialState(f.state());
    };
  const auto once = run(1);
  const auto iterated = run(5);
  EXPECT_LT(iterated.pose.translation().x(), 0.002);
  EXPECT_LT(iterated.velocity.x(), 0.15);
  EXPECT_GT(iterated.ba.x(), 0.01);
  EXPECT_NEAR(iterated.velocity.y(), 0.0, 1e-9);
  EXPECT_TRUE(once.covariance.isApprox(iterated.covariance, 1e-10));
  EXPECT_TRUE(iterated.covariance.isApprox(iterated.covariance.transpose(), 1e-12));
  EXPECT_EQ(iterated.covariance.llt().info(), Eigen::Success);
}

TEST(LioFilter, SubmapCorrectionAndRollbackWithoutPoseObservation)
{
  auto c = config();
  LioFilter f(c);
  PlaneMatcher matcher(c);
  start(f);
  for (int i = 21; i <= 50; ++i) {f.addImu({10*i*ms, bias, stationary});}
  using Cloud = PlaneMatcher::Cloud;
  auto target = std::make_shared<Cloud>();
  auto scan = std::make_shared<Cloud>();
  const Vec3 shift(0.04, -0.03, 0.02);
  for (int i = -8; i <= 8; ++i) {
    for (int j = -8; j <= 8; ++j) {
      for (int k = 0; k < 3; ++k) {
        Vec3 p;
        p[k] = 3.0;
        p[(k+1)%3] = i*0.15;
        p[(k+2)%3] = j*0.15;
        pcl::PointXYZI tp;
        tp.x = static_cast<float>(p.x());
        tp.y = static_cast<float>(p.y());
        tp.z = static_cast<float>(p.z());
        tp.intensity = 0.0f;
        target->push_back(tp);
        p -= shift;
        pcl::PointXYZI sp;
        sp.x = static_cast<float>(p.x());
        sp.y = static_cast<float>(p.y());
        sp.z = static_cast<float>(p.z());
        sp.intensity = 0.0f;
        scan->push_back(sp);
      }
    }
  }
  ASSERT_TRUE(f.predict(400*ms, Pose::Identity()));
  EXPECT_FALSE(matcher.correct(f, *scan, std::make_shared<Cloud>(), Pose::Identity()));
  EXPECT_EQ(f.state().ns, 200*ms);
  ASSERT_TRUE(matcher.correct(f, *scan, target, Pose::Identity()));
  EXPECT_LT((f.lidarPose().translation() - shift).norm(), 0.012);
  // Simulate a downstream jump gate rejecting even a successfully computed update.
  EXPECT_EQ(f.state().ns, 200*ms);
  ASSERT_TRUE(f.predict(500*ms, Pose::Identity()));
  EXPECT_LT(f.lidarPose().translation().norm(), 1e-10);
  ASSERT_TRUE(matcher.correct(f, *scan, target, Pose::Identity()));
  f.commit();
  EXPECT_LT((f.state().pose.translation() - shift).norm(), 0.005);
  EXPECT_GT((f.state().bg - bias).norm(), 1e-8);
  const auto body = f.bodyEstimate(Pose::Identity(), Pose::Identity());
  EXPECT_TRUE(body.pose_cov.allFinite());
  EXPECT_TRUE(body.twist_cov.allFinite());
}

TEST(LioFilter, NearZeroImuGapClampsTwistCovarianceAndCachedDeskewStaysInvariant)
{
  auto c = config();
  LioFilter f(c);
  Pose extrinsic = Pose::Identity();
  extrinsic.translation() = Vec3(0.25, -0.05, 0.15);
  extrinsic.linear() = Eigen::AngleAxisd(0.2, Vec3::UnitZ()).toRotationMatrix();
  start(f, extrinsic);

  // Add normal 10 ms IMU samples followed by a 100 ns micro-gap before the scan stamp.
  for (int i = 21; i <= 30; ++i) {
    ASSERT_TRUE(f.addImu({10 * i * ms, bias + Vec3(0, 0, 0.2), stationary}));
  }
  ASSERT_TRUE(f.addImu({300 * ms + 100, bias + Vec3(0, 0, 0.2), stationary}));
  ASSERT_TRUE(f.addImu({310 * ms, bias + Vec3(0, 0, 0.2), stationary}));

  ASSERT_TRUE(f.predict(300 * ms + 100, extrinsic));
  // Before prepareDeskew(), relativeLidarPose() must return nullopt.
  EXPECT_FALSE(f.relativeLidarPose(250 * ms));
  ASSERT_TRUE(f.prepareDeskew(220 * ms, 305 * ms));
  const auto before_update_250 = f.relativeLidarPose(250 * ms);
  const auto before_update_ref = f.relativeLidarPose(300 * ms + 100);
  ASSERT_TRUE(before_update_250);
  ASSERT_TRUE(before_update_ref);
  EXPECT_TRUE(before_update_ref->matrix().isApprox(Pose::Identity().matrix(), 1e-12));

  // Even after update() mutates trial_.pose without re-running prepareDeskew(),
  // the cached reference transform must remain consistent with the prepared trajectory.
  ASSERT_TRUE(f.update([](const Pose & pose) {
    PlaneSystem sys;
    for (int i = 0; i < 100; ++i) {
      sys.add(Vec3::Zero(), pose, Vec3::UnitX(), Vec3(0.05, 0, 0), 1000.0);
    }
    return sys;
  }));
  const auto after_update_250 = f.relativeLidarPose(250 * ms);
  ASSERT_TRUE(after_update_250);
  EXPECT_TRUE(after_update_250->matrix().isApprox(before_update_250->matrix(), 1e-14));

  f.commit();
  const auto body = f.bodyEstimate(Pose::Identity(), Pose::Identity());
  ASSERT_TRUE(body.twist_cov.allFinite());
  // With the 1 ms dt floor, the gyro noise contribution is bounded by gyro_noise^2 / 1e-3
  // instead of exploding by 1e7x from the 100 ns IMU spacing.
  const double max_gyro_var = body.twist_cov.bottomRightCorner<3, 3>().diagonal().maxCoeff();
  const double max_expected_gyro_var = (c.gyro_noise * c.gyro_noise) / 1e-3 + 1e-2;
  EXPECT_LT(max_gyro_var, max_expected_gyro_var);
}

TEST(LioFilter, AnalyticPhotometricJacobianMatchesFiniteDifference)
{
  Pose pose = Pose::Identity();
  pose.linear() = Eigen::AngleAxisd(-0.3, Vec3::UnitZ()).toRotationMatrix();
  pose.translation() = Vec3(0.7, -0.4, 0.2);
  const Vec3 q(1.1, 0.6, -0.5);
  const Vec3 center(0.4, -0.1, 0.3);
  const Vec3 grad(1.8, -0.9, 0.4);
  const double imean = 0.5;
  const double iquery = 0.15;
  const auto residualAt = [&](const Pose & p) {
      return imean + grad.dot(p * q - center) - iquery;
    };
  const double r = residualAt(pose);
  PlaneSystem sys;
  sys.addPhotometric(q, pose, grad, r, 1.0);
  const double eps = 1e-7;
  for (int i = 0; i < 6; ++i) {
    Pose perturbed = pose;
    if (i < 3) {perturbed.translation()[i] += eps;}
    else {perturbed.rotate(Eigen::AngleAxisd(eps, Vec3::Unit(i - 3)));}
    EXPECT_NEAR(sys.gradient[i], r * (residualAt(perturbed) - r) / eps, 1e-6);
  }
}

TEST(LioFilter, SmoothHighPassIntensityZeroesConstantAndSuppressesMultiplicativeGain)
{
  using Cloud = PlaneMatcher::Cloud;
  Cloud constant_cloud;
  for (int i = 0; i < 20; ++i) {
    pcl::PointXYZI p;
    p.x = 0.2f * i;
    p.y = 1.0f;
    p.z = 0.0f;
    p.intensity = 42.0f;
    constant_cloud.push_back(p);
  }
  applySmoothHighPassIntensity(constant_cloud, 0.75);
  for (const auto & p : constant_cloud) {
    EXPECT_FLOAT_EQ(p.intensity, 0.0f);
  }

  // Two scans of the same local reflectivity feature under a 3x multiplicative gain shift.
  Cloud low_gain, high_gain;
  for (int i = -15; i <= 15; ++i) {
    const float x = 0.15f * i;
    const float albedo = 30.0f + 15.0f * std::sin(2.0f * static_cast<float>(M_PI) * x / 1.6f);
    pcl::PointXYZI p1, p2;
    p1.x = p2.x = x;
    p1.y = p2.y = 2.0f;
    p1.z = p2.z = 0.0f;
    p1.intensity = albedo;
    p2.intensity = 3.0f * albedo;
    low_gain.push_back(p1);
    high_gain.push_back(p2);
  }
  applySmoothHighPassIntensity(low_gain, 0.75);
  applySmoothHighPassIntensity(high_gain, 0.75);
  double max_diff = 0.0;
  double max_signal = 0.0;
  for (size_t i = 0; i < low_gain.size(); ++i) {
    max_diff = std::max(max_diff, std::abs(double(low_gain[i].intensity) - high_gain[i].intensity));
    max_signal = std::max(max_signal, std::abs(double(low_gain[i].intensity)));
  }
  // High-pass preserves the local reflectivity modulation while canceling the 3x gain shift.
  EXPECT_GT(max_signal, 0.30);
  EXPECT_LT(max_diff, 0.03);
}

TEST(LioFilter, ComplementaryIntensityRecoversDegenerateCorridorLongitudinalShift)
{
  using Cloud = PlaneMatcher::Cloud;
  auto buildCorridor = [](double shift_x) {
      auto cloud = std::make_shared<Cloud>();
      for (int ix = -20; ix <= 20; ++ix) {
        const double x_world = ix * 0.20;
        const float raw_i = static_cast<float>(
          30.0 + 25.0 * std::sin(2.0 * M_PI * x_world / 1.6));
        const double x = x_world - shift_x;
        for (int iy = -10; iy <= 10; ++iy) {
          const double y = iy * 0.20;
          for (double z : {-1.5, 1.5}) {
            pcl::PointXYZI pt;
            pt.x = static_cast<float>(x);
            pt.y = static_cast<float>(y);
            pt.z = static_cast<float>(z);
            pt.intensity = raw_i;
            cloud->push_back(pt);
          }
        }
        for (int iz = -7; iz <= 7; ++iz) {
          const double z = iz * 0.20;
          for (double y : {-2.0, 2.0}) {
            pcl::PointXYZI pt;
            pt.x = static_cast<float>(x);
            pt.y = static_cast<float>(y);
            pt.z = static_cast<float>(z);
            pt.intensity = raw_i;
            cloud->push_back(pt);
          }
        }
      }
      applySmoothHighPassIntensity(*cloud, 0.75);
      return cloud;
    };

  const double true_dx = 0.08;
  auto target = buildCorridor(0.0);
  auto scan = buildCorridor(true_dx);

  auto runMode = [&](bool enable_intensity) {
      auto c = config();
      c.enable_complementary_intensity = enable_intensity;
      LioFilter f(c);
      PlaneMatcher matcher(c);
      start(f);
      for (int i = 21; i <= 40; ++i) {f.addImu({10 * i * ms, bias, stationary});}
      EXPECT_TRUE(f.predict(400 * ms, Pose::Identity()));
      EXPECT_TRUE(matcher.correct(f, *scan, target, Pose::Identity()));
      return std::tuple<double, double, double, int>(
        f.lidarPose().translation().x(), f.lastGeomRatio(),
        f.lastTotalRatio(), f.lastPhoto().count);
    };

  const auto [x_off, geom_r_off, tot_r_off, photo_off] = runMode(false);
  const auto [x_on, geom_r_on, tot_r_on, photo_on] = runMode(true);

  EXPECT_LT(geom_r_off, 1e-4);
  EXPECT_LT(std::abs(x_off), 0.005);
  EXPECT_EQ(photo_off, 0);
  EXPECT_LT(geom_r_on, 1e-4);
  EXPECT_GT(photo_on, 100);
  EXPECT_GT(tot_r_on, geom_r_on + 1e-3);
  EXPECT_NEAR(x_on, true_dx, 0.02);
}

TEST(LioFilter, ComplementaryProjectionHasZeroEffectWhenGeometryIsWellConstrained)
{
  using Cloud = PlaneMatcher::Cloud;
  auto target = std::make_shared<Cloud>();
  auto scan = std::make_shared<Cloud>();
  const Vec3 shift(0.04, -0.03, 0.02);
  for (int i = -8; i <= 8; ++i) {
    for (int j = -8; j <= 8; ++j) {
      for (int k = 0; k < 3; ++k) {
        Vec3 p;
        p[k] = 3.0;
        p[(k + 1) % 3] = i * 0.15;
        p[(k + 2) % 3] = j * 0.15;
        const float inten_target = static_cast<float>(2.0 * p[(k + 1) % 3]);
        pcl::PointXYZI tp;
        tp.x = static_cast<float>(p.x());
        tp.y = static_cast<float>(p.y());
        tp.z = static_cast<float>(p.z());
        tp.intensity = inten_target;
        target->push_back(tp);
        p -= shift;
        pcl::PointXYZI sp;
        sp.x = static_cast<float>(p.x());
        sp.y = static_cast<float>(p.y());
        sp.z = static_cast<float>(p.z());
        // Deliberately inject a conflicting photometric bias to verify zero perturbation.
        sp.intensity = inten_target + 0.4f;
        scan->push_back(sp);
      }
    }
  }

  auto runMode = [&](bool enable_intensity) {
      auto c = config();
      c.enable_complementary_intensity = enable_intensity;
      LioFilter f(c);
      PlaneMatcher matcher(c);
      start(f);
      for (int i = 21; i <= 40; ++i) {f.addImu({10 * i * ms, bias, stationary});}
      EXPECT_TRUE(f.predict(400 * ms, Pose::Identity()));
      EXPECT_TRUE(matcher.correct(f, *scan, target, Pose::Identity()));
      f.commit();
      return std::tuple<Pose, Mat15, double, int>(
        f.state().pose, f.state().covariance, f.lastGeomRatio(), f.lastPhoto().count);
    };

  const auto [pose_off, cov_off, ratio_off, photo_off] = runMode(false);
  const auto [pose_on, cov_on, ratio_on, photo_on] = runMode(true);
  EXPECT_GT(ratio_on, 0.5);
  EXPECT_GT(photo_on, 100);
  EXPECT_EQ(photo_off, 0);
  EXPECT_TRUE(pose_on.matrix().isApprox(pose_off.matrix(), 1e-12));
  EXPECT_TRUE(cov_on.isApprox(cov_off, 1e-12));
  (void)ratio_off;
}

TEST(LioFilter, MissingOrConstantSourceIntensityFallsBackToPureGeometry)
{
  using Cloud = PlaneMatcher::Cloud;
  auto buildCorridor = [](double shift_x) {
      auto cloud = std::make_shared<Cloud>();
      for (int ix = -20; ix <= 20; ++ix) {
        const double x_world = ix * 0.20;
        const float raw_i = static_cast<float>(
          30.0 + 25.0 * std::sin(2.0 * M_PI * x_world / 1.6));
        const double x = x_world - shift_x;
        for (int iy = -10; iy <= 10; ++iy) {
          const double y = iy * 0.20;
          for (double z : {-1.5, 1.5}) {
            pcl::PointXYZI pt;
            pt.x = static_cast<float>(x);
            pt.y = static_cast<float>(y);
            pt.z = static_cast<float>(z);
            pt.intensity = raw_i;
            cloud->push_back(pt);
          }
        }
        for (int iz = -7; iz <= 7; ++iz) {
          const double z = iz * 0.20;
          for (double y : {-2.0, 2.0}) {
            pcl::PointXYZI pt;
            pt.x = static_cast<float>(x);
            pt.y = static_cast<float>(y);
            pt.z = static_cast<float>(z);
            pt.intensity = raw_i;
            cloud->push_back(pt);
          }
        }
      }
      return cloud;
    };

  auto target = buildCorridor(0.0);
  ASSERT_TRUE(applySmoothHighPassIntensity(*target, 0.75));

  auto runCase = [&](float overwrite_value, bool enable_intensity, bool pass_valid_flag) {
      auto source = buildCorridor(0.0);
      for (auto & p : *source) {p.intensity = overwrite_value;}
      const bool valid = applySmoothHighPassIntensity(*source, 0.75);
      EXPECT_FALSE(valid);
      auto c = config();
      c.enable_complementary_intensity = enable_intensity;
      LioFilter f(c);
      PlaneMatcher matcher(c);
      start(f);
      for (int i = 21; i <= 40; ++i) {f.addImu({10 * i * ms, bias, stationary});}
      EXPECT_TRUE(f.predict(400 * ms, Pose::Identity()));
      EXPECT_TRUE(matcher.correct(f, *source, target, Pose::Identity(),
        pass_valid_flag ? valid : true));
      f.commit();
      return std::tuple<Pose, int>(f.state().pose, f.lastPhoto().count);
    };

  const auto [pose_off, photo_off] = runCase(0.0f, false, true);
  const auto [pose_zero_flag, photo_zero_flag] = runCase(0.0f, true, true);
  const auto [pose_zero_auto, photo_zero_auto] = runCase(0.0f, true, false);
  const auto [pose_flat_auto, photo_flat_auto] = runCase(42.0f, true, false);

  EXPECT_EQ(photo_off, 0);
  EXPECT_EQ(photo_zero_flag, 0);
  EXPECT_EQ(photo_zero_auto, 0);
  EXPECT_EQ(photo_flat_auto, 0);
  EXPECT_TRUE(pose_zero_flag.matrix().isApprox(pose_off.matrix(), 1e-12));
  EXPECT_TRUE(pose_zero_auto.matrix().isApprox(pose_off.matrix(), 1e-12));
  EXPECT_TRUE(pose_flat_auto.matrix().isApprox(pose_off.matrix(), 1e-12));
}

TEST(LioFilter, PartialDegeneracyComplementaryWeightConvergesMonotonicallyWithoutOscillation)
{
  // Single partially degenerate axis (r = 0.03, thresh = 0.06 -> alpha = 0.25) with strong Hp.
  for (double hp : {100000.0, 250000.0, 375000.0}) {
    auto c = config();
    c.iterations = 5;
    LioFilter f(c);
    start(f);
    for (int i = 21; i <= 40; ++i) {f.addImu({10 * i * ms, bias, stationary});}
    ASSERT_TRUE(f.predict(400 * ms, Pose::Identity()));
    std::vector<double> xs;
    ASSERT_TRUE(f.update([&](const Pose & pose) {
      LinearizedStep m;
      const double x = pose.translation().x();
      xs.push_back(x);
      m.geom.count = 14000;
      m.geom.information.diagonal() << 30000.0, 1000000.0, 1000000.0,
        3000000.0, 3000000.0, 3000000.0;
      m.geom.gradient[0] = 30000.0 * (x - 0.01);
      m.photo.count = 10000;
      m.photo.information(0, 0) = hp;
      m.photo.gradient[0] = hp * (x - 0.01);
      return m;
    }));
    const double final_x = f.lidarPose().translation().x();
    for (double x : xs) {
      EXPECT_GE(x, -1e-6);
      EXPECT_LE(x, 0.01005);
    }
    EXPECT_GT(final_x, 0.0085);
    EXPECT_LE(final_x, 0.01005);
  }

  // Two simultaneously weak axes with unequal alphas and off-diagonal photometric coupling.
  {
    auto c = config();
    c.iterations = 8;
    LioFilter f(c);
    start(f);
    for (int i = 21; i <= 40; ++i) {f.addImu({10 * i * ms, bias, stationary});}
    ASSERT_TRUE(f.predict(400 * ms, Pose::Identity()));
    const Eigen::Vector2d target_xy(0.010, -0.008);
    Eigen::Matrix2d H_photo_2d;
    H_photo_2d << 200000.0, 120000.0, 120000.0, 200000.0;
    ASSERT_TRUE(f.update([&](const Pose & pose) {
      LinearizedStep m;
      const Eigen::Vector2d xy = pose.translation().head<2>();
      m.geom.count = 14000;
      m.geom.information.diagonal() << 10000.0, 30000.0, 1000000.0,
        3000000.0, 3000000.0, 3000000.0;
      m.geom.gradient[0] = 10000.0 * (xy.x() - target_xy.x());
      m.geom.gradient[1] = 30000.0 * (xy.y() - target_xy.y());
      m.photo.count = 10000;
      m.photo.information.topLeftCorner<2, 2>() = H_photo_2d;
      m.photo.gradient.head<2>() = H_photo_2d * (xy - target_xy);
      return m;
    }));
    const Eigen::Vector2d est_xy = f.lidarPose().translation().head<2>();
    EXPECT_NEAR(est_xy.x(), target_xy.x(), 0.0015);
    EXPECT_NEAR(est_xy.y(), target_xy.y(), 0.0015);
  }
}

TEST(LioFilter, ConstantIntensityWithIsolatedOutlierOrNanProducesZeroPhotometricResiduals)
{
  using Cloud = PlaneMatcher::Cloud;
  auto buildCorridor = [](double shift_x) {
      auto cloud = std::make_shared<Cloud>();
      for (int ix = -20; ix <= 20; ++ix) {
        const double x_world = ix * 0.20;
        const float raw_i = static_cast<float>(
          30.0 + 25.0 * std::sin(2.0 * M_PI * x_world / 1.6));
        const double x = x_world - shift_x;
        for (int iy = -10; iy <= 10; ++iy) {
          const double y = iy * 0.20;
          for (double z : {-1.5, 1.5}) {
            pcl::PointXYZI pt;
            pt.x = static_cast<float>(x);
            pt.y = static_cast<float>(y);
            pt.z = static_cast<float>(z);
            pt.intensity = raw_i;
            cloud->push_back(pt);
          }
        }
        for (int iz = -7; iz <= 7; ++iz) {
          const double z = iz * 0.20;
          for (double y : {-2.0, 2.0}) {
            pcl::PointXYZI pt;
            pt.x = static_cast<float>(x);
            pt.y = static_cast<float>(y);
            pt.z = static_cast<float>(z);
            pt.intensity = raw_i;
            cloud->push_back(pt);
          }
        }
      }
      return cloud;
    };

  auto target = buildCorridor(0.0);
  ASSERT_TRUE(applySmoothHighPassIntensity(*target, 0.75));

  auto runConstantWithCorruptions = [&](float outlier_value, size_t num_corrupted, bool enable_intensity) {
      auto source = buildCorridor(0.0);
      for (auto & p : *source) {p.intensity = 50.0f;}
      for (size_t i = 0; i < num_corrupted && i < source->size(); ++i) {
        (*source)[i * 17 % source->size()].intensity = outlier_value;
      }
      const bool valid = applySmoothHighPassIntensity(*source, 0.75);
      EXPECT_FALSE(valid);
      auto c = config();
      c.enable_complementary_intensity = enable_intensity;
      LioFilter f(c);
      PlaneMatcher matcher(c);
      start(f);
      for (int i = 21; i <= 40; ++i) {f.addImu({10 * i * ms, bias, stationary});}
      EXPECT_TRUE(f.predict(400 * ms, Pose::Identity()));
      // Even when caller forces source_has_intensity=true, robust spread rejects the flat scan.
      EXPECT_TRUE(matcher.correct(f, *source, target, Pose::Identity(), true));
      f.commit();
      return std::tuple<Pose, int>(f.state().pose, f.lastPhoto().count);
    };

  const auto [pose_off, photo_off] = runConstantWithCorruptions(0.0f, 1, false);
  const auto [pose_one_zero, photo_one_zero] = runConstantWithCorruptions(0.0f, 1, true);
  const auto [pose_one_nan, photo_one_nan] =
    runConstantWithCorruptions(std::numeric_limits<float>::quiet_NaN(), 1, true);
  const auto [pose_many_zero, photo_many_zero] = runConstantWithCorruptions(0.0f, 20, true);

  EXPECT_EQ(photo_off, 0);
  EXPECT_EQ(photo_one_zero, 0);
  EXPECT_EQ(photo_one_nan, 0);
  EXPECT_EQ(photo_many_zero, 0);
  EXPECT_TRUE(pose_one_zero.matrix().isApprox(pose_off.matrix(), 1e-12));
  EXPECT_TRUE(pose_one_nan.matrix().isApprox(pose_off.matrix(), 1e-12));
  EXPECT_TRUE(pose_many_zero.matrix().isApprox(pose_off.matrix(), 1e-12));

  // Verify legitimate 0.0f returns are preserved while sporadic NaN returns stay NaN.
  auto textured = buildCorridor(0.05);
  size_t zero_idx = 0;
  for (size_t i = 0; i < textured->size(); ++i) {
    if (i % 8 == 0) {
      (*textured)[i].intensity = 0.0f;
      zero_idx = i;
    }
  }
  const size_t nan_idx = 3;
  (*textured)[nan_idx].intensity = std::numeric_limits<float>::quiet_NaN();
  ASSERT_TRUE(applySmoothHighPassIntensity(*textured, 0.75));
  EXPECT_TRUE(std::isfinite((*textured)[zero_idx].intensity));
  EXPECT_FALSE(std::isfinite((*textured)[nan_idx].intensity));
}
}  // namespace
}  // namespace my_nav2_frontend
