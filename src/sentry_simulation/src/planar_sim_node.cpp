#include "sentry_simulation/model.hpp"

#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace sentry_simulation
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kRayEpsilon = 1.0e-12;
constexpr std::size_t kMaxObstacleCount = 256U;
constexpr int kMaxHorizontalLidarRayCount = 4096;
constexpr int kMaxVerticalLidarRayCount = 128;
constexpr std::size_t kMaxLidarPointCount = 65536U;
constexpr int kMaxIntegrationSubsteps = 100;

geometry_msgs::msg::Quaternion yawQuaternion(double yaw)
{
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.z = std::sin(0.5 * yaw);
  quaternion.w = std::cos(0.5 * yaw);
  return quaternion;
}

double finiteParameter(const rclcpp::Node & node, const std::string & name)
{
  const double value = node.get_parameter(name).as_double();
  if (!std::isfinite(value)) {
    throw std::invalid_argument("parameter '" + name + "' must be finite");
  }
  return value;
}

void requirePositive(double value, const std::string & name)
{
  if (value <= 0.0) {
    throw std::invalid_argument("parameter '" + name + "' must be positive");
  }
}

}  // namespace

class PlanarSimNode : public rclcpp::Node
{
public:
  PlanarSimNode()
  : Node("planar_sim_node"),
    steady_start_(SteadyClock::now()),
    last_update_(steady_start_),
    last_command_(steady_start_)
  {
    declareParameters();
    loadParameters();

    const auto command_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", command_qos,
      std::bind(&PlanarSimNode::commandCallback, this, std::placeholders::_1));

    odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    auto sensor_qos = rclcpp::SensorDataQoS();
    sensor_qos.keep_last(1);
    lidar_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lidar/points", sensor_qos);
    transform_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    update_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / update_rate_hz_),
      std::bind(&PlanarSimNode::update, this));
    lidar_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / lidar_rate_hz_),
      std::bind(&PlanarSimNode::publishLidar, this));

    RCLCPP_INFO(
      get_logger(),
      "planar simulator ready | update=%.1f Hz lidar=%.1f Hz points=%dx%d runtime=%.1f s",
      update_rate_hz_, lidar_rate_hz_, lidar_horizontal_ray_count_,
      lidar_vertical_ray_count_, max_runtime_sec_);
    if (max_runtime_sec_ <= 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "max_runtime_sec <= 0: automatic shutdown is explicitly disabled");
    }
  }

private:
  using SteadyClock = std::chrono::steady_clock;

  void declareParameters()
  {
    declare_parameter("update_rate_hz", 20.0);
    declare_parameter("lidar_rate_hz", 4.0);
    declare_parameter("max_linear_speed", 0.35);
    declare_parameter("max_angular_speed", 0.8);
    declare_parameter("max_linear_acceleration", 2.0);
    declare_parameter("max_angular_acceleration", 4.0);
    declare_parameter("command_timeout_sec", 0.5);
    declare_parameter("robot_radius", 0.25);
    declare_parameter("initial_x", 0.0);
    declare_parameter("initial_y", 0.0);
    declare_parameter("initial_yaw", 0.0);
    declare_parameter("room_min_x", -5.0);
    declare_parameter("room_min_y", -4.0);
    declare_parameter("room_max_x", 5.0);
    declare_parameter("room_max_y", 4.0);
    declare_parameter("obstacles", std::vector<double>{});
    declare_parameter("lidar_horizontal_ray_count", 240);
    declare_parameter("lidar_vertical_ray_count", 12);
    declare_parameter("lidar_min_elevation", -0.261799388);
    declare_parameter("lidar_max_elevation", 0.261799388);
    declare_parameter("lidar_height", 0.826);
    declare_parameter("lidar_min_range", 0.05);
    declare_parameter("lidar_max_range", 12.0);
    declare_parameter("room_wall_thickness", 0.10);
    declare_parameter("room_wall_height", 1.0);
    declare_parameter("obstacle_height", 1.0);
    declare_parameter("max_runtime_sec", 1200.0);
  }

  void loadParameters()
  {
    update_rate_hz_ = finiteParameter(*this, "update_rate_hz");
    lidar_rate_hz_ = finiteParameter(*this, "lidar_rate_hz");
    max_linear_speed_ = finiteParameter(*this, "max_linear_speed");
    max_angular_speed_ = finiteParameter(*this, "max_angular_speed");
    max_linear_acceleration_ = finiteParameter(*this, "max_linear_acceleration");
    max_angular_acceleration_ = finiteParameter(*this, "max_angular_acceleration");
    command_timeout_sec_ = finiteParameter(*this, "command_timeout_sec");
    robot_radius_ = finiteParameter(*this, "robot_radius");
    pose_x_ = finiteParameter(*this, "initial_x");
    pose_y_ = finiteParameter(*this, "initial_y");
    pose_yaw_ = normalizeAngle(finiteParameter(*this, "initial_yaw"));
    room_ = Rectangle{
      finiteParameter(*this, "room_min_x"),
      finiteParameter(*this, "room_min_y"),
      finiteParameter(*this, "room_max_x"),
      finiteParameter(*this, "room_max_y")};
    lidar_min_range_ = finiteParameter(*this, "lidar_min_range");
    lidar_max_range_ = finiteParameter(*this, "lidar_max_range");
    lidar_min_elevation_ = finiteParameter(*this, "lidar_min_elevation");
    lidar_max_elevation_ = finiteParameter(*this, "lidar_max_elevation");
    lidar_height_ = finiteParameter(*this, "lidar_height");
    room_wall_thickness_ = finiteParameter(*this, "room_wall_thickness");
    room_wall_height_ = finiteParameter(*this, "room_wall_height");
    obstacle_height_ = finiteParameter(*this, "obstacle_height");
    max_runtime_sec_ = finiteParameter(*this, "max_runtime_sec");
    lidar_horizontal_ray_count_ = static_cast<int>(
      get_parameter("lidar_horizontal_ray_count").as_int());
    lidar_vertical_ray_count_ = static_cast<int>(
      get_parameter("lidar_vertical_ray_count").as_int());

    requirePositive(update_rate_hz_, "update_rate_hz");
    requirePositive(lidar_rate_hz_, "lidar_rate_hz");
    requirePositive(max_linear_speed_, "max_linear_speed");
    requirePositive(max_angular_speed_, "max_angular_speed");
    requirePositive(max_linear_acceleration_, "max_linear_acceleration");
    requirePositive(max_angular_acceleration_, "max_angular_acceleration");
    requirePositive(command_timeout_sec_, "command_timeout_sec");
    requirePositive(robot_radius_, "robot_radius");
    requirePositive(lidar_max_range_, "lidar_max_range");
    requirePositive(lidar_height_, "lidar_height");
    requirePositive(room_wall_thickness_, "room_wall_thickness");
    requirePositive(room_wall_height_, "room_wall_height");
    requirePositive(obstacle_height_, "obstacle_height");
    if (lidar_min_range_ < 0.0 || lidar_min_range_ >= lidar_max_range_) {
      throw std::invalid_argument(
              "lidar_min_range must be non-negative and below lidar_max_range");
    }
    if (lidar_horizontal_ray_count_ < 1 ||
      lidar_horizontal_ray_count_ > kMaxHorizontalLidarRayCount)
    {
      throw std::invalid_argument(
              "lidar_horizontal_ray_count must be in [1, 4096]");
    }
    if (lidar_vertical_ray_count_ < 2 ||
      lidar_vertical_ray_count_ > kMaxVerticalLidarRayCount)
    {
      throw std::invalid_argument(
              "lidar_vertical_ray_count must be in [2, 128]");
    }
    const auto lidar_point_count =
      static_cast<std::size_t>(lidar_horizontal_ray_count_) *
      static_cast<std::size_t>(lidar_vertical_ray_count_);
    if (lidar_point_count > kMaxLidarPointCount) {
      throw std::invalid_argument("3D lidar point count must not exceed 65536");
    }
    if (lidar_min_elevation_ >= lidar_max_elevation_ ||
      lidar_min_elevation_ <= -0.5 * kPi ||
      lidar_max_elevation_ >= 0.5 * kPi)
    {
      throw std::invalid_argument(
              "lidar elevation limits must be ordered inside (-pi/2, pi/2)");
    }
    if (room_.min_x >= room_.max_x || room_.min_y >= room_.max_y) {
      throw std::invalid_argument("room bounds must have positive width and height");
    }
    if (2.0 * room_wall_thickness_ >= room_.max_x - room_.min_x ||
      2.0 * room_wall_thickness_ >= room_.max_y - room_.min_y)
    {
      throw std::invalid_argument("room_wall_thickness is too large for the room");
    }

    const auto flat_obstacles = get_parameter("obstacles").as_double_array();
    if (flat_obstacles.size() % 4U != 0U ||
      flat_obstacles.size() / 4U > kMaxObstacleCount)
    {
      throw std::invalid_argument(
              "obstacles must contain at most 256 groups of four coordinates");
    }
    obstacles_.reserve(flat_obstacles.size() / 4U);
    for (std::size_t index = 0; index < flat_obstacles.size(); index += 4U) {
      const Rectangle obstacle{
        flat_obstacles[index], flat_obstacles[index + 1U],
        flat_obstacles[index + 2U], flat_obstacles[index + 3U]};
      if (!std::isfinite(obstacle.min_x) || !std::isfinite(obstacle.min_y) ||
        !std::isfinite(obstacle.max_x) || !std::isfinite(obstacle.max_y) ||
        obstacle.min_x >= obstacle.max_x || obstacle.min_y >= obstacle.max_y)
      {
        throw std::invalid_argument("every obstacle must be a finite, ordered rectangle");
      }
      if (obstacle.min_x <= room_.min_x || obstacle.max_x >= room_.max_x ||
        obstacle.min_y <= room_.min_y || obstacle.max_y >= room_.max_y)
      {
        throw std::invalid_argument("every obstacle must be strictly inside the room");
      }
      obstacles_.push_back(obstacle);
    }

    if (!isCircleCollisionFree({pose_x_, pose_y_}, robot_radius_, room_, obstacles_)) {
      throw std::invalid_argument("initial pose collides with the configured world");
    }
  }

  void commandCallback(const geometry_msgs::msg::Twist::SharedPtr command)
  {
    const auto finite_or_zero = [](double value) {
        return std::isfinite(value) ? value : 0.0;
      };
    target_linear_velocity_ = std::clamp(
      finite_or_zero(command->linear.x), -max_linear_speed_, max_linear_speed_);
    target_angular_velocity_ = std::clamp(
      finite_or_zero(command->angular.z), -max_angular_speed_, max_angular_speed_);
    last_command_ = SteadyClock::now();
  }

  bool motionIsCollisionFree(const Point2 & start, const Point2 & end) const
  {
    if (!isCircleCollisionFree(end, robot_radius_, room_, obstacles_)) {
      return false;
    }
    return std::none_of(
      obstacles_.begin(), obstacles_.end(),
      [&](const Rectangle & obstacle) {
        return segmentIntersectsExpandedRectangle(start, end, obstacle, robot_radius_);
      });
  }

  void integrate(double dt)
  {
    const double distance = std::abs(linear_velocity_) * dt;
    const double rotation = std::abs(angular_velocity_) * dt;
    const double linear_resolution = std::max(0.01, robot_radius_ * 0.25);
    const int substeps = std::clamp(
      static_cast<int>(std::ceil(std::max(
          distance / linear_resolution, rotation / 0.05))),
      1, kMaxIntegrationSubsteps);
    const double step_dt = dt / static_cast<double>(substeps);

    for (int step = 0; step < substeps; ++step) {
      const Point2 start{pose_x_, pose_y_};
      const double next_yaw = normalizeAngle(pose_yaw_ + angular_velocity_ * step_dt);
      Point2 candidate = start;
      if (std::abs(angular_velocity_) > 1.0e-9) {
        const double radius = linear_velocity_ / angular_velocity_;
        candidate.x += radius * (std::sin(next_yaw) - std::sin(pose_yaw_));
        candidate.y -= radius * (std::cos(next_yaw) - std::cos(pose_yaw_));
      } else {
        candidate.x += linear_velocity_ * std::cos(pose_yaw_) * step_dt;
        candidate.y += linear_velocity_ * std::sin(pose_yaw_) * step_dt;
      }

      if (motionIsCollisionFree(start, candidate)) {
        pose_x_ = candidate.x;
        pose_y_ = candidate.y;
      } else {
        linear_velocity_ = 0.0;
      }
      pose_yaw_ = next_yaw;
    }
  }

  void update()
  {
    const auto steady_now = SteadyClock::now();
    const double elapsed = std::chrono::duration<double>(steady_now - steady_start_).count();
    if (max_runtime_sec_ > 0.0 && elapsed >= max_runtime_sec_) {
      RCLCPP_INFO(get_logger(), "maximum wall runtime reached; shutting down");
      rclcpp::shutdown();
      return;
    }

    // Cap delayed callbacks so a paused process cannot jump through the world.
    const double dt = std::clamp(
      std::chrono::duration<double>(steady_now - last_update_).count(), 0.0, 0.25);
    last_update_ = steady_now;

    const bool command_fresh =
      std::chrono::duration<double>(steady_now - last_command_).count() <=
      command_timeout_sec_;
    const double requested_linear = command_fresh ? target_linear_velocity_ : 0.0;
    const double requested_angular = command_fresh ? target_angular_velocity_ : 0.0;
    linear_velocity_ = approachVelocity(
      linear_velocity_, requested_linear, max_linear_acceleration_, dt);
    angular_velocity_ = approachVelocity(
      angular_velocity_, requested_angular, max_angular_acceleration_, dt);

    integrate(dt);
    publishOdometryAndTransform();
  }

  void publishOdometryAndTransform()
  {
    const auto stamp = now();
    const auto orientation = yawQuaternion(pose_yaw_);

    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = "odom";
    odometry.child_frame_id = "base_footprint";
    odometry.pose.pose.position.x = pose_x_;
    odometry.pose.pose.position.y = pose_y_;
    odometry.pose.pose.orientation = orientation;
    odometry.twist.twist.linear.x = linear_velocity_;
    odometry.twist.twist.angular.z = angular_velocity_;
    odometry_publisher_->publish(odometry);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odometry.header;
    transform.child_frame_id = odometry.child_frame_id;
    transform.transform.translation.x = pose_x_;
    transform.transform.translation.y = pose_y_;
    transform.transform.rotation = orientation;
    transform_broadcaster_->sendTransform(transform);
  }

  void publishLidar()
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = now();
    cloud.header.frame_id = "lidar_link";
    cloud.height = 1U;
    cloud.is_dense = false;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    const auto horizontal_count = static_cast<std::size_t>(
      lidar_horizontal_ray_count_);
    const auto vertical_count = static_cast<std::size_t>(lidar_vertical_ray_count_);
    modifier.resize(horizontal_count * vertical_count);
    cloud.width = static_cast<uint32_t>(horizontal_count);
    cloud.height = static_cast<uint32_t>(vertical_count);
    cloud.row_step = cloud.point_step * cloud.width;
    sensor_msgs::PointCloud2Iterator<float> x_iterator(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y_iterator(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z_iterator(cloud, "z");

    const Point3 origin{pose_x_, pose_y_, lidar_height_};
    const double azimuth_increment =
      2.0 * kPi / static_cast<double>(lidar_horizontal_ray_count_);
    const double elevation_increment =
      (lidar_max_elevation_ - lidar_min_elevation_) /
      static_cast<double>(lidar_vertical_ray_count_ - 1);
    const float no_return = std::numeric_limits<float>::quiet_NaN();

    for (int channel = 0; channel < lidar_vertical_ray_count_; ++channel) {
      const double elevation =
        lidar_min_elevation_ + static_cast<double>(channel) * elevation_increment;
      const double cos_elevation = std::cos(elevation);
      const double sin_elevation = std::sin(elevation);
      for (int ray = 0; ray < lidar_horizontal_ray_count_;
        ++ray, ++x_iterator, ++y_iterator, ++z_iterator)
      {
        const double azimuth = -kPi + static_cast<double>(ray) * azimuth_increment;
        const double world_azimuth = pose_yaw_ + azimuth;
        const Point3 direction{
          cos_elevation * std::cos(world_azimuth),
          cos_elevation * std::sin(world_azimuth),
          sin_elevation};
        const auto hit = nearestLidarHit(origin, direction);
        if (!hit.has_value() || *hit < lidar_min_range_ || *hit > lidar_max_range_) {
          *x_iterator = no_return;
          *y_iterator = no_return;
          *z_iterator = no_return;
          continue;
        }

        *x_iterator = static_cast<float>(*hit * cos_elevation * std::cos(azimuth));
        *y_iterator = static_cast<float>(*hit * cos_elevation * std::sin(azimuth));
        *z_iterator = static_cast<float>(*hit * sin_elevation);
      }
    }
    lidar_publisher_->publish(cloud);
  }

  std::optional<double> nearestLidarHit(
    const Point3 & origin, const Point3 & direction) const
  {
    double nearest = std::numeric_limits<double>::infinity();
    const auto consider_box = [&](const Box3 & box) {
        const auto hit = rayBoxDistance(origin, direction, box);
        if (hit.has_value() && *hit > kRayEpsilon) {
          nearest = std::min(nearest, *hit);
        }
      };

    const double inner_min_x = room_.min_x + room_wall_thickness_;
    const double inner_min_y = room_.min_y + room_wall_thickness_;
    const double inner_max_x = room_.max_x - room_wall_thickness_;
    const double inner_max_y = room_.max_y - room_wall_thickness_;
    consider_box({
      room_.min_x, room_.min_y, 0.0,
      room_.max_x, inner_min_y, room_wall_height_});
    consider_box({
      room_.min_x, inner_max_y, 0.0,
      room_.max_x, room_.max_y, room_wall_height_});
    consider_box({
      room_.min_x, inner_min_y, 0.0,
      inner_min_x, inner_max_y, room_wall_height_});
    consider_box({
      inner_max_x, inner_min_y, 0.0,
      room_.max_x, inner_max_y, room_wall_height_});

    for (const auto & obstacle : obstacles_) {
      consider_box({
        obstacle.min_x, obstacle.min_y, 0.0,
        obstacle.max_x, obstacle.max_y, obstacle_height_});
    }

    if (direction.z < -kRayEpsilon) {
      const double ground_hit = -origin.z / direction.z;
      const double ground_x = origin.x + ground_hit * direction.x;
      const double ground_y = origin.y + ground_hit * direction.y;
      if (ground_x >= inner_min_x && ground_x <= inner_max_x &&
        ground_y >= inner_min_y && ground_y <= inner_max_y)
      {
        nearest = std::min(nearest, ground_hit);
      }
    }

    if (std::isfinite(nearest)) {
      return nearest;
    }
    return std::nullopt;
  }

  double update_rate_hz_{20.0};
  double lidar_rate_hz_{4.0};
  double max_linear_speed_{0.35};
  double max_angular_speed_{0.8};
  double max_linear_acceleration_{2.0};
  double max_angular_acceleration_{4.0};
  double command_timeout_sec_{0.5};
  double robot_radius_{0.25};
  double lidar_min_elevation_{-0.261799388};
  double lidar_max_elevation_{0.261799388};
  double lidar_height_{0.826};
  double lidar_min_range_{0.05};
  double lidar_max_range_{12.0};
  double room_wall_thickness_{0.10};
  double room_wall_height_{1.0};
  double obstacle_height_{1.0};
  double max_runtime_sec_{1200.0};
  int lidar_horizontal_ray_count_{240};
  int lidar_vertical_ray_count_{12};

  Rectangle room_;
  std::vector<Rectangle> obstacles_;
  double pose_x_{0.0};
  double pose_y_{0.0};
  double pose_yaw_{0.0};
  double target_linear_velocity_{0.0};
  double target_angular_velocity_{0.0};
  double linear_velocity_{0.0};
  double angular_velocity_{0.0};

  SteadyClock::time_point steady_start_;
  SteadyClock::time_point last_update_;
  SteadyClock::time_point last_command_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> transform_broadcaster_;
  rclcpp::TimerBase::SharedPtr update_timer_;
  rclcpp::TimerBase::SharedPtr lidar_timer_;
};

}  // namespace sentry_simulation

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<sentry_simulation::PlanarSimNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("planar_sim_node"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
