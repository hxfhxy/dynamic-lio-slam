#include "my_nav2_frontend/gyro_buffer.hpp"

#include <limits>

#include <gtest/gtest.h>

using my_nav2_frontend::GyroBuffer;

TEST(GyroBuffer, ClipsBothEndsAndCanRetryFromLastAcceptedCloud)
{
  GyroBuffer gyro;
  for (int i = 0; i <= 10; ++i) {
    gyro.add(i * 10'000'000, Eigen::Vector3d(0, 0, 0.1 * i));
  }
  const auto partial = gyro.rotation(5'000'000, 55'000'000);
  ASSERT_TRUE(partial);
  EXPECT_NEAR(std::atan2((*partial)(1, 0), (*partial)(0, 0)), 0.015, 1e-10);
  const auto retry = gyro.rotation(5'000'000, 105'000'000);
  ASSERT_TRUE(retry);
  EXPECT_NEAR(std::atan2((*retry)(1, 0), (*retry)(0, 0)), 0.054875, 1e-10);
}

TEST(GyroBuffer, RejectsMissingIntervalsAndIgnoresInvalidSamples)
{
  GyroBuffer gyro;
  EXPECT_FALSE(gyro.rotation(0, 100'000'000));
  gyro.add(0, Eigen::Vector3d::UnitZ());
  gyro.add(5'000'000, Eigen::Vector3d::UnitZ());
  gyro.add(5'000'000, Eigen::Vector3d::UnitX());
  gyro.add(1'000'000, Eigen::Vector3d::UnitY());
  gyro.add(9'000'000, Eigen::Vector3d(0, 0, std::numeric_limits<double>::quiet_NaN()));
  const auto rotation = gyro.rotation(0, 10'000'000);
  ASSERT_TRUE(rotation);
  EXPECT_NEAR((*rotation)(1, 0), std::sin(0.01), 1e-10);
  EXPECT_FALSE(gyro.rotation(0, 100'000'000));
  gyro.add(100'000'000, Eigen::Vector3d::UnitZ());
  EXPECT_FALSE(gyro.rotation(0, 100'000'000));
  gyro.add(105'000'000, Eigen::Vector3d::UnitZ());
  EXPECT_TRUE(gyro.rotation(100'000'000, 105'000'000));
}

TEST(GyroBuffer, SupportsReverseQueriesForMotionDeskewing)
{
  GyroBuffer gyro;
  for (int i = 0; i <= 10; ++i) {
    gyro.add(i * 10'000'000, Eigen::Vector3d(0.0, 0.0, 1.0));
  }
  const auto fwd = gyro.rotation(0, 100'000'000);
  const auto rev = gyro.rotation(100'000'000, 0);
  ASSERT_TRUE(fwd);
  ASSERT_TRUE(rev);
  EXPECT_TRUE(((*fwd) * (*rev)).isApprox(Eigen::Matrix3d::Identity(), 1e-10));
}
