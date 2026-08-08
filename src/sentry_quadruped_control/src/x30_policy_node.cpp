#include "sentry_quadruped_control/lite3_policy.hpp"
#include "sentry_quadruped_control/x30_trot_gait.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace sentry_quadruped_control
{

namespace
{

constexpr std::size_t kJointCount = Lite3Policy::kActionSize;

constexpr std::array<const char *, kJointCount> kJointNames{
  "FL_HipX_joint", "FL_HipY_joint", "FL_Knee_joint",
  "FR_HipX_joint", "FR_HipY_joint", "FR_Knee_joint",
  "HL_HipX_joint", "HL_HipY_joint", "HL_Knee_joint",
  "HR_HipX_joint", "HR_HipY_joint", "HR_Knee_joint"};

constexpr std::array<double, kJointCount> kDefaultPosition{
  0.0, -0.65, 1.30,
  0.0, -0.65, 1.30,
  0.0, -0.65, 1.30,
  0.0, -0.65, 1.30};

constexpr std::array<double, kJointCount> kActionScale{
  0.125, 0.25, 0.25,
  0.125, 0.25, 0.25,
  0.125, 0.25, 0.25,
  0.125, 0.25, 0.25};

constexpr std::array<double, kJointCount> kTorqueLimit{
  84.0, 84.0, 150.0,
  84.0, 84.0, 150.0,
  84.0, 84.0, 150.0,
  84.0, 84.0, 150.0};

constexpr std::array<double, kJointCount> kJointLower{
  -0.323, -2.967, 0.349,
  -0.585, -2.967, 0.349,
  -0.323, -2.967, 0.349,
  -0.585, -2.967, 0.349};

constexpr std::array<double, kJointCount> kJointUpper{
  0.585, 0.262, 2.531,
  0.323, 0.262, 2.531,
  0.585, 0.262, 2.531,
  0.323, 0.262, 2.531};

bool finite(double value)
{
  return std::isfinite(value);
}

double normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace

class X30PolicyNode : public rclcpp::Node
{
public:
  X30PolicyNode()
  : Node("x30_policy_controller")
  {
    const auto model_path = declare_parameter<std::string>("model_path", "");
    policy_enabled_ = declare_parameter<bool>("policy_enabled", true);
    control_mode_ = declare_parameter<std::string>("control_mode", "physical_walk");
    command_interface_ = declare_parameter<std::string>("command_interface", "position");
    policy_residual_scale_ = declare_parameter<double>("policy_residual_scale", 0.0);
    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 50.0);
    command_timeout_sec_ = declare_parameter<double>("command_timeout_sec", 0.5);
    state_timeout_sec_ = declare_parameter<double>("state_timeout_sec", 0.25);
    stand_duration_sec_ = declare_parameter<double>("stand_duration_sec", 2.0);
    raw_action_limit_ = declare_parameter<double>("raw_action_limit", 4.0);
    joint_command_rate_limit_ = declare_parameter<double>("joint_command_rate_limit", 6.0);
    position_kp_ = declare_parameter<double>("position_kp", 100.0);
    position_kd_ = declare_parameter<double>("position_kd", 2.5);
    joint_limit_margin_ = declare_parameter<double>("joint_limit_margin", 0.02);
    heading_hold_kp_ = declare_parameter<double>("heading_hold_kp", 1.5);
    heading_hold_kd_ = declare_parameter<double>("heading_hold_kd", 0.30);
    heading_command_deadband_ = declare_parameter<double>("heading_command_deadband", 0.01);

    if (control_rate_hz_ <= 0.0 || command_timeout_sec_ <= 0.0 ||
      state_timeout_sec_ <= 0.0 || stand_duration_sec_ < 0.0 ||
      raw_action_limit_ <= 0.0 || joint_command_rate_limit_ <= 0.0 ||
      position_kp_ <= 0.0 || position_kd_ < 0.0 ||
      joint_limit_margin_ < 0.0 || policy_residual_scale_ < 0.0 ||
      policy_residual_scale_ > 1.0 || heading_hold_kp_ < 0.0 ||
      heading_hold_kd_ < 0.0 || heading_command_deadband_ < 0.0)
    {
      throw std::invalid_argument("quadruped controller parameters must be positive");
    }
    if (control_mode_ != "physical_walk" && control_mode_ != "hybrid_trot" &&
      control_mode_ != "trot" && control_mode_ != "lite3")
    {
      throw std::invalid_argument(
              "control_mode must be physical_walk, hybrid_trot, trot, or lite3");
    }
    if (command_interface_ != "position" && command_interface_ != "effort") {
      throw std::invalid_argument("command_interface must be position or effort");
    }

    policy_ = std::make_unique<Lite3Policy>(model_path);
    previous_command_ = kDefaultPosition;
    joint_position_ = kDefaultPosition;

    command_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/x30_leg_controller/commands", 10);
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      "/quadruped_controller/status", rclcpp::QoS(1).transient_local());

    cmd_vel_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&X30PolicyNode::on_cmd_vel, this, std::placeholders::_1));
    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      std::bind(&X30PolicyNode::on_joint_state, this, std::placeholders::_1));
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", rclcpp::SensorDataQoS(),
      std::bind(&X30PolicyNode::on_imu, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
    control_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&X30PolicyNode::control_step, this));

    set_status("waiting_for_joint_state");
    RCLCPP_WARN(
      get_logger(),
      "Quadruped mode=%s uses foot-ground contact; verify gains before hardware deployment",
      control_mode_.c_str());
  }

private:
  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    command_[0] = std::clamp(message->linear.x, -0.8, 0.8);
    command_[1] = std::clamp(message->linear.y, -0.8, 0.8);
    command_[2] = std::clamp(message->angular.z, -0.8, 0.8);
    command_stamp_ = now();
    have_command_ = true;
  }

  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    std::array<bool, kJointCount> updated{};
    for (std::size_t message_index = 0; message_index < message->name.size(); ++message_index) {
      for (std::size_t joint_index = 0; joint_index < kJointCount; ++joint_index) {
        if (message->name[message_index] != kJointNames[joint_index]) {
          continue;
        }
        if (message_index >= message->position.size() ||
          !finite(message->position[message_index]))
        {
          continue;
        }
        joint_position_[joint_index] = message->position[message_index];
        if (message_index < message->velocity.size() &&
          finite(message->velocity[message_index]))
        {
          joint_velocity_[joint_index] = message->velocity[message_index];
        } else {
          joint_velocity_[joint_index] = 0.0;
        }
        updated[joint_index] = true;
        break;
      }
    }

    const bool complete_message = std::all_of(updated.begin(), updated.end(), [](bool value) {
      return value;
    });
    if (complete_message) {
      joint_stamp_ = now();
      have_joint_state_ = true;
    }
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr message)
  {
    const auto & orientation = message->orientation;
    if (!finite(orientation.x) || !finite(orientation.y) ||
      !finite(orientation.z) || !finite(orientation.w) ||
      !finite(message->angular_velocity.x) ||
      !finite(message->angular_velocity.y) ||
      !finite(message->angular_velocity.z))
    {
      return;
    }

    tf2::Quaternion quaternion(
      orientation.x, orientation.y, orientation.z, orientation.w);
    if (quaternion.length2() < 1e-8) {
      return;
    }
    quaternion.normalize();
    const auto gravity_body = tf2::quatRotate(
      quaternion.inverse(), tf2::Vector3(0.0, 0.0, -1.0));

    angular_velocity_[0] = message->angular_velocity.x;
    angular_velocity_[1] = message->angular_velocity.y;
    angular_velocity_[2] = message->angular_velocity.z;
    projected_gravity_[0] = gravity_body.x();
    projected_gravity_[1] = gravity_body.y();
    projected_gravity_[2] = gravity_body.z();
    yaw_ = std::atan2(
      2.0 * (quaternion.w() * quaternion.z() + quaternion.x() * quaternion.y()),
      1.0 - 2.0 * (quaternion.y() * quaternion.y() + quaternion.z() * quaternion.z()));
    imu_stamp_ = now();
    have_imu_ = true;
  }

  bool fresh(const rclcpp::Time & stamp, double timeout_sec, const rclcpp::Time & current) const
  {
    const double age = (current - stamp).seconds();
    return age >= -0.05 && age <= timeout_sec;
  }

  void control_step()
  {
    const auto current = now();
    if (!have_joint_state_ || !fresh(joint_stamp_, state_timeout_sec_, current)) {
      stand_transition_started_ = false;
      have_control_time_ = false;
      heading_hold_active_ = false;
      trot_gait_.reset();
      last_action_.fill(0.0);
      publish_target(kDefaultPosition);
      set_status("waiting_for_joint_state");
      return;
    }

    if (!stand_transition_started_ || current < stand_start_time_) {
      stand_start_position_ = joint_position_;
      stand_start_time_ = current;
      stand_transition_started_ = true;
      have_control_time_ = false;
      heading_hold_active_ = false;
      trot_gait_.reset();
    }

    const double stand_elapsed = (current - stand_start_time_).seconds();
    if (stand_elapsed < stand_duration_sec_) {
      const double progress = stand_duration_sec_ > 0.0 ?
        std::clamp(stand_elapsed / stand_duration_sec_, 0.0, 1.0) : 1.0;
      std::array<double, kJointCount> target{};
      for (std::size_t index = 0; index < kJointCount; ++index) {
        target[index] = stand_start_position_[index] +
          progress * (kDefaultPosition[index] - stand_start_position_[index]);
      }
      last_action_.fill(0.0);
      publish_target(target);
      set_status("standing_up");
      return;
    }

    if (!policy_enabled_) {
      have_control_time_ = false;
      heading_hold_active_ = false;
      trot_gait_.reset();
      last_action_.fill(0.0);
      publish_target(kDefaultPosition);
      set_status("policy_disabled_safe_stand");
      return;
    }

    const bool uses_policy = control_mode_ == "hybrid_trot" || control_mode_ == "lite3";
    if (!have_imu_ || !fresh(imu_stamp_, state_timeout_sec_, current)) {
      have_control_time_ = false;
      heading_hold_active_ = false;
      trot_gait_.reset();
      last_action_.fill(0.0);
      publish_target(kDefaultPosition);
      set_status("imu_timeout_safe_stand");
      return;
    }

    std::array<double, 3> active_command{};
    if (have_command_ && fresh(command_stamp_, command_timeout_sec_, current)) {
      active_command = command_;
    }

    double dt = 1.0 / control_rate_hz_;
    if (have_control_time_ && current >= last_control_time_) {
      dt = std::clamp((current - last_control_time_).seconds(), 0.0, 0.10);
    }
    last_control_time_ = current;
    have_control_time_ = true;

    std::array<double, kJointCount> target = kDefaultPosition;
    bool trot_active = false;
    if (control_mode_ != "lite3") {
      double gait_yaw_command = active_command[2];
      const bool moving_straight = std::abs(active_command[0]) >= 0.015 &&
        std::abs(active_command[2]) <= heading_command_deadband_;
      if (moving_straight) {
        if (!heading_hold_active_) {
          heading_reference_ = yaw_;
          heading_hold_active_ = true;
        }
        const double heading_error = normalize_angle(heading_reference_ - yaw_);
        gait_yaw_command = std::clamp(
          active_command[2] + heading_hold_kp_ * heading_error -
          heading_hold_kd_ * angular_velocity_[2],
          -0.8,
          0.8);
      } else {
        heading_hold_active_ = false;
      }

      target = trot_gait_.step(active_command[0], active_command[1], gait_yaw_command, dt);
      for (std::size_t joint = 0; joint < kJointCount; ++joint) {
        trot_active = trot_active || std::abs(target[joint] - kDefaultPosition[joint]) > 0.005;
      }
      if (!uses_policy) {
        last_action_.fill(0.0);
        publish_target(target);
        set_status(
          trot_active ?
          (control_mode_ == "physical_walk" ? "physical_walk_active" : "x30_trot_active") :
          "standing_ready");
        return;
      }
      if (!trot_active) {
        last_action_.fill(0.0);
        publish_target(kDefaultPosition);
        set_status("standing_ready");
        return;
      }
    }

    std::array<float, Lite3Policy::kObservationSize> observation{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
      observation[axis] = static_cast<float>(angular_velocity_[axis] * 0.25);
      observation[3 + axis] = static_cast<float>(projected_gravity_[axis]);
      observation[6 + axis] = static_cast<float>(active_command[axis]);
    }
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      observation[9 + joint] = static_cast<float>(
        joint_position_[joint] - kDefaultPosition[joint]);
      observation[21 + joint] = static_cast<float>(joint_velocity_[joint] * 0.05);
      observation[33 + joint] = static_cast<float>(last_action_[joint]);
    }

    try {
      const auto raw_action = policy_->infer(observation);
      for (std::size_t joint = 0; joint < kJointCount; ++joint) {
        if (!finite(raw_action[joint])) {
          throw std::runtime_error("policy produced a non-finite action");
        }
        last_action_[joint] = std::clamp(
          static_cast<double>(raw_action[joint]), -raw_action_limit_, raw_action_limit_);
        const double policy_offset = kActionScale[joint] * last_action_[joint];
        if (control_mode_ == "lite3") {
          target[joint] = kDefaultPosition[joint] + policy_offset;
        } else {
          target[joint] += policy_residual_scale_ * policy_offset;
        }
      }
      publish_target(target);
      set_status(control_mode_ == "lite3" ? "lite3_policy_active" : "hybrid_trot_active");
    } catch (const std::exception & error) {
      last_action_.fill(0.0);
      if (control_mode_ == "hybrid_trot") {
        publish_target(target);
        set_status("policy_error_trot_fallback");
      } else {
        publish_target(kDefaultPosition);
        set_status("policy_error_safe_stand");
      }
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "Lite3 policy inference failed: %s", error.what());
    }
  }

  void publish_target(const std::array<double, kJointCount> & target)
  {
    std_msgs::msg::Float64MultiArray message;
    message.data.resize(kJointCount);
    const double max_step = joint_command_rate_limit_ / control_rate_hz_;

    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      const double lower = kJointLower[joint] + joint_limit_margin_;
      const double upper = kJointUpper[joint] - joint_limit_margin_;
      const double safe_target = finite(target[joint]) ?
        std::clamp(target[joint], lower, upper) : kDefaultPosition[joint];
      previous_command_[joint] = std::clamp(
        safe_target,
        previous_command_[joint] - max_step,
        previous_command_[joint] + max_step);
      if (command_interface_ == "position") {
        message.data[joint] = previous_command_[joint];
      } else {
        const double torque = position_kp_ *
          (previous_command_[joint] - joint_position_[joint]) -
          position_kd_ * joint_velocity_[joint];
        message.data[joint] = std::clamp(torque, -kTorqueLimit[joint], kTorqueLimit[joint]);
      }
    }
    command_publisher_->publish(message);
  }

  void set_status(const std::string & status)
  {
    if (status == status_) {
      return;
    }
    status_ = status;
    std_msgs::msg::String message;
    message.data = status;
    status_publisher_->publish(message);
    RCLCPP_INFO(get_logger(), "Quadruped controller state: %s", status.c_str());
  }

  bool policy_enabled_{true};
  std::string control_mode_{"physical_walk"};
  std::string command_interface_{"position"};
  double policy_residual_scale_{0.0};
  double control_rate_hz_{50.0};
  double command_timeout_sec_{0.5};
  double state_timeout_sec_{0.25};
  double stand_duration_sec_{2.0};
  double raw_action_limit_{4.0};
  double joint_command_rate_limit_{6.0};
  double position_kp_{100.0};
  double position_kd_{2.5};
  double joint_limit_margin_{0.02};
  double heading_hold_kp_{1.5};
  double heading_hold_kd_{0.30};
  double heading_command_deadband_{0.01};

  std::unique_ptr<Lite3Policy> policy_;
  X30TrotGait trot_gait_;
  std::array<double, 3> command_{};
  std::array<double, 3> angular_velocity_{};
  std::array<double, 3> projected_gravity_{0.0, 0.0, -1.0};
  double yaw_{0.0};
  double heading_reference_{0.0};
  std::array<double, kJointCount> joint_position_{};
  std::array<double, kJointCount> joint_velocity_{};
  std::array<double, kJointCount> last_action_{};
  std::array<double, kJointCount> previous_command_{};
  std::array<double, kJointCount> stand_start_position_{};
  bool have_command_{false};
  bool have_joint_state_{false};
  bool have_imu_{false};
  bool stand_transition_started_{false};
  bool have_control_time_{false};
  bool heading_hold_active_{false};
  rclcpp::Time command_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time joint_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time imu_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time stand_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_control_time_{0, 0, RCL_ROS_TIME};
  std::string status_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace sentry_quadruped_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<sentry_quadruped_control::X30PolicyNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("x30_policy_controller"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
