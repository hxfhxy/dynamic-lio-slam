#include <cmath>
#include <limits>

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
        target->emplace_back(p.x(), p.y(), p.z());
        p -= shift;
        scan->emplace_back(p.x(), p.y(), p.z());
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
}  // namespace
}  // namespace my_nav2_frontend
