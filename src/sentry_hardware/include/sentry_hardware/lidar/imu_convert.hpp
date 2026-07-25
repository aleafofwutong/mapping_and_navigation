// Copyright (c) 2026 TsingYun RoboMaster
// 将 rs_driver::ImuData 转换为 sensor_msgs::msg::Imu
// 参考：rslidar_sdk src/source/source_pointcloud_ros.hpp (ROS2_FOUND 部分)

#pragma once

#include <sensor_msgs/msg/imu.hpp>

#include <rs_driver/msg/imu_data_msg.hpp>

namespace sentry_hardware {

inline sensor_msgs::msg::Imu toRosMsg(
    const std::shared_ptr<robosense::lidar::ImuData>& data,
    const std::string& frame_id)
{
  sensor_msgs::msg::Imu imu_msg;

  imu_msg.header.stamp =
      rclcpp::Time(static_cast<uint64_t>(data->timestamp * 1e9));
  imu_msg.header.frame_id = frame_id;

  // 角速度 (rad/s)
  imu_msg.angular_velocity.x = data->angular_velocity_x;
  imu_msg.angular_velocity.y = data->angular_velocity_y;
  imu_msg.angular_velocity.z = data->angular_velocity_z;

  // 加速度 (m/s^2)
  imu_msg.linear_acceleration.x = data->linear_acceleration_x;
  imu_msg.linear_acceleration.y = data->linear_acceleration_y;
  imu_msg.linear_acceleration.z = data->linear_acceleration_z;

  // 不给 orientation 赋值（RS-AIRY IMU 只提供角速度和加速度）
  // 协方差保持默认值 0（未知）

  return imu_msg;
}

}  // namespace sentry_hardware
