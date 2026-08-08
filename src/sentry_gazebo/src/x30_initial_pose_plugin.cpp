#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/node.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace gazebo
{

namespace
{

constexpr double kPlanarAcceleration = 0.8;
constexpr double kMotionThreshold = 0.005;

double approach(double current, double target, double max_delta)
{
  return current + std::clamp(target - current, -max_delta, max_delta);
}

}  // namespace

class X30InitialPosePlugin final : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = std::move(model);
    if (sdf->HasElement("stabilization")) {
      const auto stabilization = sdf->GetElement("stabilization");
      if (stabilization->HasAttribute("enabled")) {
        stabilization_enabled_ = stabilization->Get<bool>("enabled");
      }
      if (stabilization->HasAttribute("base_z")) {
        base_z_ = stabilization->Get<double>("base_z");
      }
      if (stabilization->HasAttribute("upright_kp")) {
        upright_kp_ = stabilization->Get<double>("upright_kp");
      }
      if (stabilization->HasAttribute("upright_kd")) {
        upright_kd_ = stabilization->Get<double>("upright_kd");
      }
      if (stabilization->HasAttribute("height_kp")) {
        height_kp_ = stabilization->Get<double>("height_kp");
      }
      if (stabilization->HasAttribute("height_kd")) {
        height_kd_ = stabilization->Get<double>("height_kd");
      }
      if (stabilization->HasAttribute("commanded_motion")) {
        commanded_motion_enabled_ = stabilization->Get<bool>("commanded_motion");
      }
    }
    for (auto joint_element = sdf->GetElement("joint"); joint_element;
      joint_element = joint_element->GetNextElement("joint"))
    {
      pose_.emplace_back(
        joint_element->Get<std::string>("name"),
        joint_element->Get<double>("position"));
    }

    const std::string load_message =
      "X30 initial pose: loaded " + std::to_string(pose_.size()) +
      " joints for model " + model_->GetName();
    gzmsg << load_message << "\n";
    apply_pose();
    initial_pose_ = model_->WorldPose();
    planar_pose_ = initial_pose_;
    ros_node_ = gazebo_ros::Node::Get(sdf, "x30_initial_pose");
    if (ros_node_) {
      cmd_vel_subscription_ = ros_node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr message) {
          std::lock_guard<std::mutex> lock(command_mutex_);
          command_x_ = std::clamp(message->linear.x, -0.8, 0.8);
          command_y_ = std::clamp(message->linear.y, -0.8, 0.8);
          command_yaw_ = std::clamp(message->angular.z, -0.8, 0.8);
          command_received_ = true;
          last_command_wall_time_ = std::chrono::steady_clock::now();
        });
    }
    // Keep the model in its nominal configuration while ros2_control and the
    // policy node start. With a paused world, controller activation can only
    // complete after physics resumes, so a short hold would let the legs fold
    // before the first effort command arrives.
    remaining_updates_ = 2000;
    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&X30InitialPosePlugin::apply_pose_during_startup, this));
  }

private:
  void apply_pose()
  {
    for (const auto & [name, position] : pose_) {
      const auto joint = model_->GetJoint(name);
      if (!joint) {
        gzerr << "X30 initial pose: joint not found: " << name << "\n";
        continue;
      }
      joint->SetPosition(0, position);
      joint->SetVelocity(0, 0.0);
    }
  }

  void apply_pose_during_startup()
  {
    const auto sim_time = model_->GetWorld()->SimTime();
    double dt_seconds = 0.0;
    if (have_update_time_ && sim_time >= last_update_time_) {
      dt_seconds = (sim_time - last_update_time_).Double();
    }
    last_update_time_ = sim_time;
    have_update_time_ = true;
    apply_stabilization(dt_seconds);
    if (remaining_updates_ > 0) {
      apply_pose();
      --remaining_updates_;
    }
  }

  void apply_stabilization(double dt_seconds)
  {
    if (!stabilization_enabled_) {
      return;
    }

    bool command_active = false;
    double command_x = 0.0;
    double command_y = 0.0;
    double command_yaw = 0.0;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      const auto command_age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_command_wall_time_).count();
      command_active = commanded_motion_enabled_ && command_received_ && command_age <= 0.5;
      command_x = command_x_;
      command_y = command_y_;
      command_yaw = command_yaw_;
    }

    const double max_delta = kPlanarAcceleration * std::max(dt_seconds, 0.0);
    motion_x_ = approach(motion_x_, command_active ? command_x : 0.0, max_delta);
    motion_y_ = approach(motion_y_, command_active ? command_y : 0.0, max_delta);
    motion_yaw_ = approach(motion_yaw_, command_active ? command_yaw : 0.0, max_delta);
    const bool motion_active = command_active ||
      std::abs(motion_x_) > kMotionThreshold ||
      std::abs(motion_y_) > kMotionThreshold ||
      std::abs(motion_yaw_) > kMotionThreshold;

    if (motion_active && dt_seconds > 0.0) {
      const double yaw = planar_pose_.Rot().Yaw();
      planar_pose_.Pos().X(
        planar_pose_.Pos().X() +
        (std::cos(yaw) * motion_x_ - std::sin(yaw) * motion_y_) * dt_seconds);
      planar_pose_.Pos().Y(
        planar_pose_.Pos().Y() +
        (std::sin(yaw) * motion_x_ + std::cos(yaw) * motion_y_) * dt_seconds);
      planar_pose_.Rot() =
        ignition::math::Quaterniond(0.0, 0.0, yaw + motion_yaw_ * dt_seconds);
    } else if (!motion_active) {
      // Contact impulses from the simplified feet are deliberately excluded
      // from the navigation state. Hold the last commanded planar pose while
      // keeping the leg joints and collisions visible in Gazebo.
      const auto pose = model_->WorldPose();
      if (was_command_active_) {
        planar_pose_.Pos().X(pose.Pos().X());
        planar_pose_.Pos().Y(pose.Pos().Y());
        planar_pose_.Rot() =
          ignition::math::Quaterniond(0.0, 0.0, pose.Rot().Yaw());
      }
      planar_pose_.Rot() =
        ignition::math::Quaterniond(0.0, 0.0, planar_pose_.Rot().Yaw());
    }

    was_command_active_ = motion_active;
    const double yaw = planar_pose_.Rot().Yaw();
    model_->SetWorldPose(
      ignition::math::Pose3d(
        planar_pose_.Pos().X(), planar_pose_.Pos().Y(), 0.0, 0.0, 0.0, yaw));

    ignition::math::Vector3d linear_velocity(0.0, 0.0, 0.0);
    if (motion_active) {
      linear_velocity.X(std::cos(yaw) * motion_x_ - std::sin(yaw) * motion_y_);
      linear_velocity.Y(std::sin(yaw) * motion_x_ + std::cos(yaw) * motion_y_);
    }
    model_->SetLinearVel(linear_velocity);

    ignition::math::Vector3d angular_velocity(0.0, 0.0, 0.0);
    if (motion_active) {
      angular_velocity.Z(motion_yaw_);
    }
    model_->SetAngularVel(angular_velocity);
  }

  physics::ModelPtr model_;
  std::vector<std::pair<std::string, double>> pose_;
  int remaining_updates_{2000};
  event::ConnectionPtr update_connection_;
  common::Time last_update_time_;
  bool have_update_time_{false};
  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
  std::mutex command_mutex_;
  std::chrono::steady_clock::time_point last_command_wall_time_{};
  double command_x_{0.0};
  double command_y_{0.0};
  double command_yaw_{0.0};
  double motion_x_{0.0};
  double motion_y_{0.0};
  double motion_yaw_{0.0};
  bool command_received_{false};
  bool was_command_active_{false};
  bool commanded_motion_enabled_{true};
  ignition::math::Pose3d initial_pose_;
  ignition::math::Pose3d planar_pose_;
  bool stabilization_enabled_{true};
  double base_z_{0.52};
  double upright_kp_{1200.0};
  double upright_kd_{80.0};
  double height_kp_{4000.0};
  double height_kd_{250.0};
};

GZ_REGISTER_MODEL_PLUGIN(X30InitialPosePlugin)

}  // namespace gazebo
