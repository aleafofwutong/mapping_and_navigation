// Copyright (c) 2026 TsingYun RoboMaster
// ROS 原始包重放：订阅 RslidarPacket 并交给有界 SourceDriver 解码。

#pragma once

#include <atomic>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sentry_interfaces/msg/rslidar_packet.hpp>

#include "sentry_hardware/lidar/packet_convert.hpp"
#include "sentry_hardware/lidar/source_driver.hpp"

namespace sentry_hardware {

class SourcePacketRos {
public:
  using PointCloudCallback = SourceDriver::PointCloudCallback;
  using PacketCallback = SourceDriver::PacketCallback;
  using ImuDataCallback = SourceDriver::ImuDataCallback;

  SourcePacketRos() = default;
  ~SourcePacketRos();

  bool init(
      const robosense::lidar::RSDriverParam& param,
      const std::string& recv_topic,
      int queue_depth,
      bool enable_imu,
      bool enable_packets);
  void start();
  void stop();

  void regPointCloudCallback(PointCloudCallback cb);
  void regPacketCallback(PacketCallback cb);
  void regImuDataCallback(ImuDataCallback cb);

private:
  void putPacket(const sentry_interfaces::msg::RslidarPacket::SharedPtr msg);

  SourceDriver source_driver_;
  std::shared_ptr<rclcpp::Node> sub_node_;
  rclcpp::Subscription<sentry_interfaces::msg::RslidarPacket>::SharedPtr sub_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::atomic<bool> running_{false};
};

inline SourcePacketRos::~SourcePacketRos()
{
  stop();
}

inline bool SourcePacketRos::init(
    const robosense::lidar::RSDriverParam& param,
    const std::string& recv_topic,
    int queue_depth,
    bool enable_imu,
    bool enable_packets)
{
  if (queue_depth < 1) {
    return false;
  }
  if (!source_driver_.init(param, enable_imu, enable_packets)) {
    return false;
  }

  sub_node_ = std::make_shared<rclcpp::Node>("lidar_packet_source");
  executor_ =
      std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(sub_node_);
  sub_ = sub_node_->create_subscription<sentry_interfaces::msg::RslidarPacket>(
      recv_topic,
      rclcpp::QoS(rclcpp::KeepLast(queue_depth)).best_effort(),
      std::bind(&SourcePacketRos::putPacket, this, std::placeholders::_1));
  return true;
}

inline void SourcePacketRos::start()
{
  if (!executor_ || !sub_node_) {
    throw std::runtime_error("SourcePacketRos is not initialized");
  }
  if (running_.exchange(true)) {
    return;
  }

  source_driver_.start();
  spin_thread_ = std::thread([this]() {
    try {
      executor_->spin();
    } catch (const std::exception& error) {
      std::cerr << "[RS ERROR] packet executor failed: " << error.what()
                << std::endl;
    }
  });
}

inline void SourcePacketRos::stop()
{
  if (!running_.exchange(false)) {
    source_driver_.stop();
    return;
  }

  if (executor_) {
    executor_->cancel();
  }
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  source_driver_.stop();
  if (executor_ && sub_node_) {
    executor_->remove_node(sub_node_);
  }
  sub_.reset();
  sub_node_.reset();
  executor_.reset();
}

inline void SourcePacketRos::regPointCloudCallback(PointCloudCallback cb)
{
  source_driver_.regPointCloudCallback(std::move(cb));
}

inline void SourcePacketRos::regPacketCallback(PacketCallback cb)
{
  source_driver_.regPacketCallback(std::move(cb));
}

inline void SourcePacketRos::regImuDataCallback(ImuDataCallback cb)
{
  source_driver_.regImuDataCallback(std::move(cb));
}

inline void SourcePacketRos::putPacket(
    const sentry_interfaces::msg::RslidarPacket::SharedPtr msg)
{
  if (!running_.load(std::memory_order_acquire) || !msg) {
    return;
  }
  try {
    source_driver_.decodePacket(toRsMsg(*msg));
  } catch (const std::exception& error) {
    RCLCPP_WARN_THROTTLE(
        sub_node_->get_logger(), *sub_node_->get_clock(), 5000,
        "Dropping invalid raw packet: %s", error.what());
  }
}

}  // namespace sentry_hardware
