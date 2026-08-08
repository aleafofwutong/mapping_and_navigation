#ifndef SENTRY_QUADRUPED_CONTROL__X30_TROT_GAIT_HPP_
#define SENTRY_QUADRUPED_CONTROL__X30_TROT_GAIT_HPP_

#include <array>
#include <utility>

namespace sentry_quadruped_control
{

class X30TrotGait
{
public:
  static constexpr std::size_t kJointCount = 12;

  X30TrotGait();

  // Backward-compatible sagittal command overload used by older callers.
  std::array<double, kJointCount> step(
    double linear_x, double angular_z, double dt_seconds);
  std::array<double, kJointCount> step(
    double linear_x, double linear_y, double angular_z, double dt_seconds);
  void reset();

  static std::pair<double, double> sagittal_inverse_kinematics(
    double foot_x, double foot_down);

private:
  static double approach(double current, double target, double max_delta);

  static std::array<double, 3> inverse_kinematics(
    double foot_x, double foot_y, double foot_down, double thigh_y);

  double phase_{0.0};
  double linear_x_{0.0};
  double linear_y_{0.0};
  double angular_z_{0.0};
};

}  // namespace sentry_quadruped_control

#endif  // SENTRY_QUADRUPED_CONTROL__X30_TROT_GAIT_HPP_
