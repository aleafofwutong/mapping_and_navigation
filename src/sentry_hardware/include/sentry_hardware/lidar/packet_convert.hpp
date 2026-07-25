// Copyright (c) 2026 TsingYun RoboMaster
// RslidarPacket (ROS) ↔ Packet (rs_driver) 双向转换
// 参考：rslidar_sdk src/source/source_packet_ros.hpp (ROS2_FOUND 部分)

#pragma once

#include <sentry_interfaces/msg/rslidar_packet.hpp>

#include <rs_driver/msg/packet.hpp>

namespace sentry_hardware {

// ROS → rs_driver (用于 ROS bag 重放时喂入 LidarDriver::decodePacket)
inline robosense::lidar::Packet toRsMsg(
    const sentry_interfaces::msg::RslidarPacket& ros_msg)
{
  robosense::lidar::Packet rs_pkt;
  rs_pkt.timestamp = ros_msg.header.stamp.sec +
                     static_cast<double>(ros_msg.header.stamp.nanosec) / 1e9;
  rs_pkt.is_difop       = ros_msg.is_difop;
  rs_pkt.is_frame_begin = ros_msg.is_frame_begin;

  for (size_t i = 0; i < ros_msg.data.size(); ++i) {
    rs_pkt.buf_.emplace_back(ros_msg.data[i]);
  }

  return rs_pkt;
}

// rs_driver → ROS (用于发布原始雷达包)
inline sentry_interfaces::msg::RslidarPacket toRosMsg(
    const robosense::lidar::Packet& rs_pkt,
    const std::string& frame_id)
{
  sentry_interfaces::msg::RslidarPacket ros_msg;

  ros_msg.header.stamp.sec =
      static_cast<uint32_t>(std::floor(rs_pkt.timestamp));
  ros_msg.header.stamp.nanosec =
      static_cast<uint32_t>(std::round((rs_pkt.timestamp - ros_msg.header.stamp.sec) * 1e9));
  ros_msg.header.frame_id = frame_id;
  ros_msg.is_difop       = rs_pkt.is_difop;
  ros_msg.is_frame_begin = rs_pkt.is_frame_begin;

  for (size_t i = 0; i < rs_pkt.buf_.size(); ++i) {
    ros_msg.data.emplace_back(rs_pkt.buf_[i]);
  }

  return ros_msg;
}

}  // namespace sentry_hardware
