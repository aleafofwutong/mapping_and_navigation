// Copyright (c) 2026 TsingYun RoboMaster
// 将 rs_driver::PointCloudT<PointXYZIRT> 安全转换为 PointCloud2。

#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <rs_driver/msg/point_cloud_msg.hpp>

namespace sentry_hardware {

using PointXYZIRT = ::PointXYZIRT;
using PointCloudT = ::PointCloudT<PointXYZIRT>;

inline sensor_msgs::msg::PointCloud2 toRosMsg(
    const PointCloudT& rs_msg,
    const std::string& frame_id)
{
  constexpr std::size_t kMaxRosPointCloudBytes = 64U * 1024U * 1024U;

  if (frame_id.empty()) {
    throw std::invalid_argument("point cloud frame_id is empty");
  }
  if (!std::isfinite(rs_msg.timestamp) || rs_msg.timestamp < 0.0) {
    throw std::invalid_argument("point cloud timestamp is invalid");
  }

  const std::size_t width = rs_msg.width;
  const std::size_t height = rs_msg.height;
  if (height == 0 || width > std::numeric_limits<std::size_t>::max() / height ||
      width * height != rs_msg.points.size()) {
    throw std::invalid_argument("point cloud dimensions do not match point count");
  }
  if (width > std::numeric_limits<uint32_t>::max() ||
      height > std::numeric_limits<uint32_t>::max()) {
    throw std::length_error("point cloud dimensions exceed ROS limits");
  }

  sensor_msgs::msg::PointCloud2 ros_msg;
  ros_msg.fields.reserve(6);
  int offset = 0;
  offset = addPointField(
      ros_msg, "x", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(
      ros_msg, "y", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(
      ros_msg, "z", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(
      ros_msg, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(
      ros_msg, "ring", 1, sensor_msgs::msg::PointField::UINT16, offset);
  offset = addPointField(
      ros_msg, "timestamp", 1, sensor_msgs::msg::PointField::FLOAT64, offset);

  const std::size_t point_step = static_cast<std::size_t>(offset);
  if (rs_msg.points.size() > kMaxRosPointCloudBytes / point_step) {
    throw std::length_error("point cloud exceeds the 64 MiB ROS message limit");
  }

  ros_msg.width = static_cast<uint32_t>(width);
  ros_msg.height = static_cast<uint32_t>(height);
  ros_msg.point_step = static_cast<uint32_t>(point_step);
  ros_msg.row_step = static_cast<uint32_t>(width * point_step);
  ros_msg.is_dense = rs_msg.is_dense;
  ros_msg.data.resize(rs_msg.points.size() * point_step);

  sensor_msgs::PointCloud2Iterator<float> iter_x(ros_msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(ros_msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(ros_msg, "z");
  sensor_msgs::PointCloud2Iterator<float> iter_intensity(ros_msg, "intensity");
  sensor_msgs::PointCloud2Iterator<uint16_t> iter_ring(ros_msg, "ring");
  sensor_msgs::PointCloud2Iterator<double> iter_timestamp(ros_msg, "timestamp");

  for (const auto& point : rs_msg.points) {
    *iter_x = point.x;
    *iter_y = point.y;
    *iter_z = point.z;
    *iter_intensity = point.intensity;
    *iter_ring = point.ring;
    *iter_timestamp = point.timestamp;
    ++iter_x;
    ++iter_y;
    ++iter_z;
    ++iter_intensity;
    ++iter_ring;
    ++iter_timestamp;
  }

  int64_t seconds = static_cast<int64_t>(std::floor(rs_msg.timestamp));
  int64_t nanoseconds = static_cast<int64_t>(
      std::llround((rs_msg.timestamp - static_cast<double>(seconds)) * 1e9));
  if (nanoseconds >= 1000000000LL) {
    ++seconds;
    nanoseconds -= 1000000000LL;
  }
  if (seconds < 0 || seconds > std::numeric_limits<int32_t>::max()) {
    throw std::out_of_range("point cloud timestamp exceeds ROS time range");
  }
  ros_msg.header.stamp.sec = static_cast<int32_t>(seconds);
  ros_msg.header.stamp.nanosec = static_cast<uint32_t>(nanoseconds);
  ros_msg.header.frame_id = frame_id;
  return ros_msg;
}

}  // namespace sentry_hardware
