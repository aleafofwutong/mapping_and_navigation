#include "sentry_quadruped_control/x30_trot_gait.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>

namespace sentry_quadruped_control
{

TEST(X30TrotGait, ReturnsNominalStandWhenStopped)
{
  X30TrotGait gait;
  const auto target = gait.step(0.0, 0.0, 0.02);
  for (std::size_t leg = 0; leg < 4; ++leg) {
    EXPECT_DOUBLE_EQ(target[leg * 3], 0.0);
    EXPECT_NEAR(target[leg * 3 + 1], -0.65, 1e-9);
    EXPECT_NEAR(target[leg * 3 + 2], 1.30, 1e-9);
  }
}

TEST(X30TrotGait, UsesFourBeatSingleLegSwing)
{
  X30TrotGait gait;
  constexpr double thigh_length = 0.30;
  constexpr double shank_length = 0.31;
  constexpr double standing_height =
    thigh_length * std::cos(-0.65) + shank_length * std::cos(0.65);
  std::array<bool, 4> observed_swing{};

  for (int step = 0; step < 300; ++step) {
    const auto target = gait.step(0.35, 0.0, 0.02);
    std::size_t swinging_legs = 0;
    for (std::size_t leg = 0; leg < 4; ++leg) {
      const double hip = target[leg * 3 + 1];
      const double knee = target[leg * 3 + 2];
      const double foot_down =
        thigh_length * std::cos(hip) + shank_length * std::cos(hip + knee);
      if (foot_down < standing_height - 0.005) {
        observed_swing[leg] = true;
        ++swinging_legs;
      }
    }
    EXPECT_LE(swinging_legs, 1U);
  }

  for (bool swung : observed_swing) {
    EXPECT_TRUE(swung);
  }
}

TEST(X30TrotGait, StaysInsideX30SagittalJointLimits)
{
  X30TrotGait gait;
  for (int step = 0; step < 1000; ++step) {
    const double turn = step < 500 ? 0.8 : -0.8;
    const auto target = gait.step(0.8, turn, 0.02);
    for (std::size_t leg = 0; leg < 4; ++leg) {
      EXPECT_GE(target[leg * 3 + 1], -2.967);
      EXPECT_LE(target[leg * 3 + 1], 0.262);
      EXPECT_GE(target[leg * 3 + 2], 0.349);
      EXPECT_LE(target[leg * 3 + 2], 2.531);
    }
  }
}

TEST(X30TrotGait, RampsIntoAndOutOfMotionWithoutJointJumps)
{
  X30TrotGait gait;
  constexpr double maximum_raw_joint_step = 0.20;
  auto previous = gait.step(0.0, 0.0, 0.02);
  for (int step = 0; step < 100; ++step) {
    const auto target = gait.step(0.35, 0.15, 0.02);
    for (std::size_t joint = 0; joint < target.size(); ++joint) {
      EXPECT_LT(std::abs(target[joint] - previous[joint]), maximum_raw_joint_step);
    }
    previous = target;
  }

  for (int step = 0; step < 100; ++step) {
    const auto target = gait.step(0.0, 0.0, 0.02);
    for (std::size_t joint = 0; joint < target.size(); ++joint) {
      EXPECT_LT(std::abs(target[joint] - previous[joint]), maximum_raw_joint_step);
    }
    previous = target;
  }
  for (std::size_t leg = 0; leg < 4; ++leg) {
    EXPECT_NEAR(previous[leg * 3 + 1], -0.65, 1e-9);
    EXPECT_NEAR(previous[leg * 3 + 2], 1.30, 1e-9);
  }
}

TEST(X30TrotGait, StartsAtHighControlRates)
{
  X30TrotGait gait;
  std::array<double, X30TrotGait::kJointCount> target{};
  for (int step = 0; step < 500; ++step) {
    target = gait.step(0.35, 0.0, 0.002);
  }

  bool left_nominal_stand = true;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    left_nominal_stand = left_nominal_stand &&
      std::abs(target[leg * 3 + 1] + 0.65) < 0.005 &&
      std::abs(target[leg * 3 + 2] - 1.30) < 0.005;
  }
  EXPECT_FALSE(left_nominal_stand);
}

TEST(X30TrotGait, UsesHipXForLateralMotion)
{
  X30TrotGait gait;
  std::array<double, X30TrotGait::kJointCount> target{};
  for (int step = 0; step < 150; ++step) {
    target = gait.step(0.0, 0.35, 0.0, 0.02);
  }

  bool has_abduction_motion = false;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    has_abduction_motion = has_abduction_motion ||
      std::abs(target[leg * 3]) > 0.01;
  }
  EXPECT_TRUE(has_abduction_motion);
}

}  // namespace sentry_quadruped_control
