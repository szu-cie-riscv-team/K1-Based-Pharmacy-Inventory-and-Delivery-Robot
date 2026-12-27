#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "k1muse_communication/chassis_odometry.hpp"

namespace
{

constexpr double kHalfPi = 1.57079632679489661923;

k1muse_interfaces::msg::ChassisStatus make_status()
{
  k1muse_interfaces::msg::ChassisStatus status;
  status.header.stamp.sec = 42;
  status.header.stamp.nanosec = 99;
  status.tick_ms = 1234;
  status.wcs_x = 3.0F;
  status.wcs_y = -2.0F;
  status.wcs_direction = static_cast<float>(kHalfPi);
  status.wcs_vx = 2.0F;
  status.wcs_vy = 3.0F;
  status.omega = -0.5F;
  return status;
}

}  // namespace

TEST(ChassisOdometry, MapsPoseVelocityAndTransform)
{
  const auto output = k1muse_communication::make_chassis_odometry(make_status());

  EXPECT_EQ(output.odometry.header.stamp.sec, 42);
  EXPECT_EQ(output.odometry.header.stamp.nanosec, 99U);
  EXPECT_EQ(output.odometry.header.frame_id, "odom");
  EXPECT_EQ(output.odometry.child_frame_id, "base_link");
  EXPECT_DOUBLE_EQ(output.odometry.pose.pose.position.x, 3.0);
  EXPECT_DOUBLE_EQ(output.odometry.pose.pose.position.y, -2.0);
  EXPECT_NEAR(output.odometry.pose.pose.orientation.z, std::sqrt(0.5), 1e-6);
  EXPECT_NEAR(output.odometry.pose.pose.orientation.w, std::sqrt(0.5), 1e-6);
  EXPECT_NEAR(output.odometry.twist.twist.linear.x, 3.0, 1e-6);
  EXPECT_NEAR(output.odometry.twist.twist.linear.y, -2.0, 1e-6);
  EXPECT_DOUBLE_EQ(output.odometry.twist.twist.angular.z, -0.5);

  EXPECT_EQ(output.transform.header, output.odometry.header);
  EXPECT_EQ(output.transform.child_frame_id, output.odometry.child_frame_id);
  EXPECT_DOUBLE_EQ(output.transform.transform.translation.x, 3.0);
  EXPECT_DOUBLE_EQ(output.transform.transform.translation.y, -2.0);
  EXPECT_EQ(output.transform.transform.rotation, output.odometry.pose.pose.orientation);
}

TEST(ChassisOdometry, DetectsTickRegression)
{
  EXPECT_FALSE(k1muse_communication::is_tick_regression(100, 100));
  EXPECT_FALSE(k1muse_communication::is_tick_regression(100, 101));
  EXPECT_TRUE(k1muse_communication::is_tick_regression(100, 99));
}

TEST(ChassisOdometry, RejectsNonFiniteMotion)
{
  auto status = make_status();
  EXPECT_TRUE(k1muse_communication::has_finite_motion(status));

  status.wcs_x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(k1muse_communication::has_finite_motion(status));
  status = make_status();
  status.wcs_direction = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(k1muse_communication::has_finite_motion(status));
  status = make_status();
  status.omega = -std::numeric_limits<float>::infinity();
  EXPECT_FALSE(k1muse_communication::has_finite_motion(status));
}
