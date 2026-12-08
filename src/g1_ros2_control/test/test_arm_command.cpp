#include "g1_ros2_control/arm_command.hpp"

#include <gtest/gtest.h>
#include <limits>

using g1_ros2_control::ArmCommand;
using g1_ros2_control::Mode;
using g1_ros2_control::ramp_weight;

TEST(ArmCommand, IntegratesFromMeasuredAndClampsBothDirections)
{
  ArmCommand arm{-1.0, 1.0};
  arm.reset(0.25);
  EXPECT_DOUBLE_EQ(arm.update(Mode::velocity, 0.5, 0.25), 0.5);
  EXPECT_DOUBLE_EQ(arm.target, 0.375);
  EXPECT_DOUBLE_EQ(arm.update(Mode::velocity, 2.0, 1.0), 2.0);
  EXPECT_DOUBLE_EQ(arm.target, 1.0);
  arm.update(Mode::velocity, -4.0, 1.0);
  EXPECT_DOUBLE_EQ(arm.target, -1.0);
  arm.reset(0.5);
  arm.update(Mode::velocity, -1.0, 0.25);
  EXPECT_DOUBLE_EQ(arm.target, 0.25);
}

TEST(ArmCommand, PositionAndInvalidCommandsHoldWithZeroVelocity)
{
  ArmCommand arm{-1.0, 1.0};
  EXPECT_DOUBLE_EQ(arm.update(Mode::position, 2.0, 0.01), 0.0);
  EXPECT_DOUBLE_EQ(arm.target, 1.0);
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(arm.update(Mode::position, nan, 0.01), 0.0);
  EXPECT_DOUBLE_EQ(arm.update(Mode::velocity, nan, 0.01), 0.0);
  EXPECT_DOUBLE_EQ(arm.update(Mode::velocity, -1.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(arm.update(Mode::hold, -1.0, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(arm.target, 1.0);
}

TEST(WeightRamp, BoundedRampUpAndDown)
{
  EXPECT_DOUBLE_EQ(ramp_weight(-0.25, 1.0, 0.0, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(ramp_weight(0.25, 1.0, 0.0, 1.0), 0.25);
  EXPECT_DOUBLE_EQ(ramp_weight(2.0, 1.0, 0.0, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(ramp_weight(0.5, 1.0, 1.0, 0.0), 0.5);
  EXPECT_DOUBLE_EQ(ramp_weight(1.0, 1.0, 1.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(ramp_weight(0.5, 1.0, 0.5, 0.0), 0.25);
  EXPECT_DOUBLE_EQ(ramp_weight(0.0, 0.0, 0.0, 1.0), 1.0);
}
