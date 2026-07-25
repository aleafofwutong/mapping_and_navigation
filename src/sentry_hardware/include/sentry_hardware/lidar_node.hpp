// Copyright (c) 2026 TsingYun RoboMaster
// 哨兵激光雷达驱动节点 — 根据 msg_source 参数选择数据源并发布点云/原始包/IMU
// 参考：rslidar_sdk node/rslidar_sdk_node.cpp + src/manager/node_manager.hpp

#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sentry_interfaces/msg/rslidar_packet.hpp>

#include "sentry_hardware/lidar/imu_convert.hpp"
#include "sentry_hardware/lidar/packet_convert.hpp"
#include "sentry_hardware/lidar/point_cloud_convert.hpp"
#include "sentry_hardware/lidar/source_driver.hpp"
#include "sentry_hardware/lidar/source_packet_ros.hpp"

namespace sentry_hardware {

class LidarNode : public rclcpp::Node {
public:
  explicit LidarNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  void declareAndLoadParameters();
  void validateParameters() const;
  void setupPublishers();
  void initSource();

  robosense::lidar::RSDriverParam buildDriverParam(
      robosense::lidar::InputType input_type) const;
  void registerCallbacks(SourceDriver& source);
  void registerCallbacks(SourcePacketRos& source);

  // === 通用参数 ===
  int msg_source_{1};
  std::string lidar_type_str_{"RSAIRY"};
  std::string frame_id_{"lidar_link"};
  std::string point_cloud_topic_{"/lidar/points"};
  std::string packet_topic_{"/lidar/packets"};
  std::string imu_topic_{"/lidar/imu"};
  bool publish_point_cloud_{true};
  bool publish_packets_{false};
  bool publish_imu_{false};
  int packet_queue_depth_{32};
  int imu_queue_depth_{10};

  // === 解码器参数 ===
  float min_distance_{0.2f};
  float max_distance_{20.0f};
  float start_angle_{0.0f};
  float end_angle_{360.0f};
  bool use_lidar_clock_{false};
  bool dense_points_{false};
  bool ts_first_point_{true};
  bool wait_for_difop_{true};

  // === 在线/PCAP 网络参数 ===
  int msop_port_{6699};
  int difop_port_{7788};
  int imu_port_{6688};
  std::string host_address_{"0.0.0.0"};
  std::string group_address_{"0.0.0.0"};
  int socket_recv_buf_{106496};

  // === PCAP 专用参数 ===
  std::string pcap_path_;
  bool pcap_repeat_{false};
  double pcap_rate_{1.0};

  // === ROS 包模式专用参数 ===
  std::string ros_recv_packet_topic_{"/lidar/packets_recv"};

  // === 数据源（二选一） ===
  std::unique_ptr<SourceDriver> source_driver_;
  std::unique_ptr<SourcePacketRos> source_packet_ros_;

  // === 发布者（仅在对应开关启用时创建） ===
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_point_cloud_;
  rclcpp::Publisher<sentry_interfaces::msg::RslidarPacket>::SharedPtr pub_packet_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
};

}  // namespace sentry_hardware
