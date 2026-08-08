#include "sentry_quadruped_control/x30_trot_gait.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace sentry_quadruped_control
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kThighLength = 0.30;
constexpr double kShankLength = 0.31;
constexpr double kMaximumCommand = 0.80;
constexpr double kDefaultHip = -0.65;
constexpr double kDefaultKnee = 1.30;
constexpr double kDefaultThighOffsetY = 0.11675;
const double kNeutralFootX =
  kThighLength * std::sin(kDefaultHip) +
  kShankLength * std::sin(kDefaultHip + kDefaultKnee);
const double kStandingHeight =
  kThighLength * std::cos(kDefaultHip) +
  kShankLength * std::cos(kDefaultHip + kDefaultKnee);
constexpr double kDutyFactor = 0.75;
constexpr double kMaximumStride = 0.16;
// The stride is derived from v * stance_time. Keeping this at 1.0 makes the
// foot travel distance match the commanded body velocity instead of adding an
// unexplained gain between the root motion adapter and the leg trajectory.
constexpr double kStrideGain = 1.0;
constexpr double kFootClearance = 0.055;
constexpr double kFullClearanceSpeed = 0.20;
constexpr double kSpeedRamp = 0.80;
constexpr double kMovingThreshold = 0.015;

constexpr std::array<double, 4> kHipX{0.291, 0.291, -0.291, -0.291};
constexpr std::array<double, 4> kHipY{0.08, -0.08, 0.08, -0.08};
constexpr std::array<double, 4> kThighY{
  kDefaultThighOffsetY, -kDefaultThighOffsetY,
  kDefaultThighOffsetY, -kDefaultThighOffsetY};

double cosine_progress(double value)
{
  const double clamped = std::clamp(value, 0.0, 1.0);
  return 0.5 - 0.5 * std::cos(kPi * clamped);
}

}  // namespace

X30TrotGait::X30TrotGait() = default;

std::array<double, X30TrotGait::kJointCount> X30TrotGait::step(
  double linear_x, double angular_z, double dt_seconds)
{
  return step(linear_x, 0.0, angular_z, dt_seconds);
}

std::array<double, X30TrotGait::kJointCount> X30TrotGait::step(
  double linear_x, double linear_y, double angular_z, double dt_seconds)
{
  const double dt = std::clamp(dt_seconds, 0.0, 0.10);
  linear_x = std::clamp(linear_x, -kMaximumCommand, kMaximumCommand);
  linear_y = std::clamp(linear_y, -kMaximumCommand, kMaximumCommand);
  angular_z = std::clamp(angular_z, -kMaximumCommand, kMaximumCommand);
  linear_x_ = approach(linear_x_, linear_x, kSpeedRamp * dt);
  linear_y_ = approach(linear_y_, linear_y, kSpeedRamp * dt);
  angular_z_ = approach(angular_z_, angular_z, kSpeedRamp * dt);

  std::array<double, 4> leg_speed{};
  double maximum_speed = 0.0;
  for (std::size_t leg = 0; leg < leg_speed.size(); ++leg) {
    const double leg_vx = linear_x_ - angular_z_ * kHipY[leg];
    const double leg_vy = linear_y_ + angular_z_ * kHipX[leg];
    leg_speed[leg] = std::hypot(leg_vx, leg_vy);
    maximum_speed = std::max(maximum_speed, leg_speed[leg]);
  }

  const double maximum_target = std::max({
    std::abs(linear_x), std::abs(linear_y), std::abs(angular_z)});
  if (maximum_speed < kMovingThreshold && maximum_target < kMovingThreshold) {
    reset();
    return {
      0.0, kDefaultHip, kDefaultKnee,
      0.0, kDefaultHip, kDefaultKnee,
      0.0, kDefaultHip, kDefaultKnee,
      0.0, kDefaultHip, kDefaultKnee};
  }

  const double speed_ratio = std::clamp(maximum_speed / kMaximumCommand, 0.0, 1.0);
  const double clearance_ratio = std::clamp(
    maximum_speed / kFullClearanceSpeed, 0.0, 1.0);
  const double cadence = 1.0 + 1.5 * speed_ratio;
  phase_ = std::fmod(phase_ + cadence * dt, 1.0);

  std::array<double, kJointCount> target{};
  constexpr std::array<double, 4> phase_offset{0.0, 0.5, 0.75, 0.25};

  for (std::size_t leg = 0; leg < 4; ++leg) {
    const double leg_vx = linear_x_ - angular_z_ * kHipY[leg];
    const double leg_vy = linear_y_ + angular_z_ * kHipX[leg];
    const double side_speed = leg_speed[leg];
    const double stride = std::min(
      std::abs(side_speed) * kDutyFactor / cadence * kStrideGain, kMaximumStride);
    double leg_phase = std::fmod(phase_ + phase_offset[leg], 1.0);
    if (leg_phase < 0.0) {
      leg_phase += 1.0;
    }

    double normalized_x = 0.0;
    double lift = 0.0;
    if (leg_phase < kDutyFactor) {
      // During support the foot must move backward at the same instantaneous
      // velocity as the commanded body motion. A cosine here only matches the
      // average displacement and makes the foot visibly slide on the ground.
      normalized_x = 0.5 - leg_phase / kDutyFactor;
    } else {
      const double swing_phase = (leg_phase - kDutyFactor) / (1.0 - kDutyFactor);
      const double swing_progress = cosine_progress(swing_phase);
      normalized_x = -0.5 + swing_progress;
      lift = kFootClearance * std::sin(kPi * swing_phase) * clearance_ratio;
    }

    const double direction_x = side_speed > kMovingThreshold ? leg_vx / side_speed : 0.0;
    const double direction_y = side_speed > kMovingThreshold ? leg_vy / side_speed : 0.0;
    const double foot_x = kNeutralFootX + direction_x * stride * normalized_x;
    const double foot_y = kThighY[leg] + direction_y * stride * normalized_x;
    const auto joint_target = inverse_kinematics(
      foot_x, foot_y, kStandingHeight - lift, kThighY[leg]);
    const std::size_t joint_index = leg * 3;
    target[joint_index] = joint_target[0];
    target[joint_index + 1] = joint_target[1];
    target[joint_index + 2] = joint_target[2];
  }
  return target;
}

void X30TrotGait::reset()
{
  phase_ = 0.0;
  linear_x_ = 0.0;
  linear_y_ = 0.0;
  angular_z_ = 0.0;
}

std::array<double, 3> X30TrotGait::inverse_kinematics(
  double foot_x, double foot_y, double foot_down, double thigh_y)
{
  const double lateral_radius = std::hypot(foot_y, foot_down);
  const double safe_radius = std::max(lateral_radius, std::abs(thigh_y) + 1e-6);
  const double lateral_angle = std::atan2(-foot_down, foot_y);
  const double offset_angle = std::acos(std::clamp(thigh_y / safe_radius, -1.0, 1.0));
  const double hip_x = -lateral_angle - offset_angle;
  const double sagittal_down =
    foot_y * std::sin(hip_x) + foot_down * std::cos(hip_x);
  const auto [hip_y, knee] = sagittal_inverse_kinematics(foot_x, sagittal_down);
  return {hip_x, hip_y, knee};
}

std::pair<double, double> X30TrotGait::sagittal_inverse_kinematics(
  double foot_x, double foot_down)
{
  const double distance_squared = foot_x * foot_x + foot_down * foot_down;
  const double cosine_knee = std::clamp(
    (distance_squared - kThighLength * kThighLength - kShankLength * kShankLength) /
    (2.0 * kThighLength * kShankLength),
    -1.0,
    1.0);
  const double knee = std::acos(cosine_knee);
  const double target_angle = std::atan2(foot_x, foot_down);
  const double triangle_angle = std::atan2(
    kShankLength * std::sin(knee),
    kThighLength + kShankLength * std::cos(knee));
  return {target_angle - triangle_angle, knee};
}

double X30TrotGait::approach(double current, double target, double max_delta)
{
  return current + std::clamp(target - current, -max_delta, max_delta);
}

}  // namespace sentry_quadruped_control
