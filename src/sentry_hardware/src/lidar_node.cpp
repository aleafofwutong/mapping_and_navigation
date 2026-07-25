// Copyright (c) 2026 TsingYun RoboMaster
// 哨兵激光雷达驱动节点实现

#include "sentry_hardware/lidar_node.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#include <rs_driver/driver/driver_param.hpp>

namespace sentry_hardware {
namespace {

bool isSupportedLidarType(const std::string& type)
{
  static constexpr std::array<const char*, 20> kSupportedTypes = {
      "RS16", "RS32", "RSBP", "RSHELIOS", "RSHELIOS_16P", "RS128",
      "RS80", "RS48", "RSP128", "RSP80", "RSP48", "RSM1", "RSM2",
      "RSM3", "RSE1", "RSMX", "RSEMX", "RSAIRY", "RSFAIRY",
      "RSM1_JUMBO"};
  for (const auto* supported : kSupportedTypes) {
    if (type == supported) {
      return true;
    }
  }
  return false;
}

void requirePort(const char* name, int value)
{
  if (value < 1 || value > 65535) {
    throw std::invalid_argument(
        std::string(name) + " must be in [1, 65535], got " +
        std::to_string(value));
  }
}

void requireNonEmpty(const char* name, const std::string& value)
{
  if (value.empty()) {
    throw std::invalid_argument(std::string(name) + " must not be empty");
  }
}

}  // namespace

LidarNode::LidarNode(const rclcpp::NodeOptions& options)
    : Node("lidar_node", options)
{
  declareAndLoadParameters();
  validateParameters();
  setupPublishers();
  initSource();
}

void LidarNode::declareAndLoadParameters()
{
  msg_source_ = this->declare_parameter("msg_source", 1);
  lidar_type_str_ = this->declare_parameter("lidar_type", std::string("RSAIRY"));
  frame_id_ = this->declare_parameter("frame_id", std::string("lidar_link"));
  point_cloud_topic_ =
      this->declare_parameter("point_cloud_topic", std::string("/lidar/points"));
  packet_topic_ =
      this->declare_parameter("packet_topic", std::string("/lidar/packets"));
  imu_topic_ = this->declare_parameter("imu_topic", std::string("/lidar/imu"));
  publish_point_cloud_ = this->declare_parameter("publish_point_cloud", true);
  publish_packets_ = this->declare_parameter("publish_packets", false);
  publish_imu_ = this->declare_parameter("publish_imu", false);
  packet_queue_depth_ = this->declare_parameter("packet_queue_depth", 32);
  imu_queue_depth_ = this->declare_parameter("imu_queue_depth", 10);

  min_distance_ = this->declare_parameter("min_distance", 0.2f);
  max_distance_ = this->declare_parameter("max_distance", 20.0f);
  start_angle_ = this->declare_parameter("start_angle", 0.0f);
  end_angle_ = this->declare_parameter("end_angle", 360.0f);
  use_lidar_clock_ = this->declare_parameter("use_lidar_clock", false);
  dense_points_ = this->declare_parameter("dense_points", false);
  ts_first_point_ = this->declare_parameter("ts_first_point", true);
  wait_for_difop_ = this->declare_parameter("wait_for_difop", true);

  msop_port_ = this->declare_parameter("msop_port", 6699);
  difop_port_ = this->declare_parameter("difop_port", 7788);
  imu_port_ = this->declare_parameter("imu_port", 6688);
  host_address_ =
      this->declare_parameter("host_address", std::string("0.0.0.0"));
  group_address_ =
      this->declare_parameter("group_address", std::string("0.0.0.0"));
  socket_recv_buf_ = this->declare_parameter("socket_recv_buf", 106496);

  pcap_path_ = this->declare_parameter("pcap_path", std::string(""));
  pcap_repeat_ = this->declare_parameter("pcap_repeat", false);
  pcap_rate_ = this->declare_parameter("pcap_rate", 1.0);

  ros_recv_packet_topic_ = this->declare_parameter(
      "ros_recv_packet_topic", std::string("/lidar/packets_recv"));
}

void LidarNode::validateParameters() const
{
  if (msg_source_ < 1 || msg_source_ > 3) {
    throw std::invalid_argument(
        "msg_source must be 1 (online), 2 (ROS packet), or 3 (PCAP), got " +
        std::to_string(msg_source_));
  }
  if (!isSupportedLidarType(lidar_type_str_)) {
    throw std::invalid_argument("unsupported lidar_type: " + lidar_type_str_);
  }

  requireNonEmpty("frame_id", frame_id_);
  if (publish_point_cloud_) {
    requireNonEmpty("point_cloud_topic", point_cloud_topic_);
  }
  if (publish_packets_) {
    requireNonEmpty("packet_topic", packet_topic_);
  }
  if (publish_imu_) {
    requireNonEmpty("imu_topic", imu_topic_);
  }
  if (msg_source_ == 2) {
    requireNonEmpty("ros_recv_packet_topic", ros_recv_packet_topic_);
  }

  if (packet_queue_depth_ < 1 || packet_queue_depth_ > 1024) {
    throw std::invalid_argument("packet_queue_depth must be in [1, 1024]");
  }
  if (imu_queue_depth_ < 1 || imu_queue_depth_ > 1024) {
    throw std::invalid_argument("imu_queue_depth must be in [1, 1024]");
  }
  if (!std::isfinite(min_distance_) || !std::isfinite(max_distance_) ||
      min_distance_ < 0.0f || max_distance_ <= min_distance_) {
    throw std::invalid_argument(
        "distance range must be finite and satisfy 0 <= min_distance < max_distance");
  }
  if (!std::isfinite(start_angle_) || !std::isfinite(end_angle_) ||
      start_angle_ < 0.0f || start_angle_ > 360.0f || end_angle_ < 0.0f ||
      end_angle_ > 360.0f) {
    throw std::invalid_argument("start_angle and end_angle must be in [0, 360]");
  }

  requirePort("msop_port", msop_port_);
  requirePort("difop_port", difop_port_);
  requirePort("imu_port", imu_port_);
  if (socket_recv_buf_ <= 0) {
    throw std::invalid_argument("socket_recv_buf must be greater than zero");
  }
  requireNonEmpty("host_address", host_address_);
  requireNonEmpty("group_address", group_address_);

  if (!std::isfinite(pcap_rate_) || pcap_rate_ <= 0.0) {
    throw std::invalid_argument("pcap_rate must be finite and greater than zero");
  }
  if (msg_source_ == 3) {
    requireNonEmpty("pcap_path", pcap_path_);
    const std::filesystem::path path(pcap_path_);
    std::error_code error;
    if (!path.is_absolute()) {
      throw std::invalid_argument("pcap_path must be an absolute path: " + pcap_path_);
    }
    if (!std::filesystem::is_regular_file(path, error) || error) {
      throw std::invalid_argument(
          "pcap_path must name a readable regular file: " + pcap_path_);
    }
  }
}

void LidarNode::setupPublishers()
{
  if (publish_point_cloud_) {
    auto qos = rclcpp::SensorDataQoS();
    qos.keep_last(1).best_effort();
    pub_point_cloud_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>(point_cloud_topic_, qos);
  }
  if (publish_packets_) {
    pub_packet_ = this->create_publisher<sentry_interfaces::msg::RslidarPacket>(
        packet_topic_, rclcpp::QoS(rclcpp::KeepLast(packet_queue_depth_)));
  }
  if (publish_imu_) {
    pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS().keep_last(imu_queue_depth_).best_effort());
  }
}

robosense::lidar::RSDriverParam LidarNode::buildDriverParam(
    robosense::lidar::InputType input_type) const
{
  robosense::lidar::RSDriverParam param;
  param.lidar_type = robosense::lidar::strToLidarType(lidar_type_str_);
  param.input_type = input_type;
  param.frame_id = frame_id_;

  param.input_param.msop_port = static_cast<uint16_t>(msop_port_);
  param.input_param.difop_port = static_cast<uint16_t>(difop_port_);
  param.input_param.imu_port = static_cast<uint16_t>(imu_port_);
  param.input_param.host_address = host_address_;
  param.input_param.group_address = group_address_;
  param.input_param.socket_recv_buf = static_cast<uint32_t>(socket_recv_buf_);
  param.input_param.pcap_path = pcap_path_;
  param.input_param.pcap_repeat = pcap_repeat_;
  param.input_param.pcap_rate = static_cast<float>(pcap_rate_);

  param.decoder_param.min_distance = min_distance_;
  param.decoder_param.max_distance = max_distance_;
  param.decoder_param.start_angle = start_angle_;
  param.decoder_param.end_angle = end_angle_;
  param.decoder_param.use_lidar_clock = use_lidar_clock_;
  param.decoder_param.dense_points = dense_points_;
  param.decoder_param.ts_first_point = ts_first_point_;
  param.decoder_param.wait_for_difop = wait_for_difop_;
  return param;
}

void LidarNode::registerCallbacks(SourceDriver& source)
{
  if (publish_point_cloud_) {
    source.regPointCloudCallback([this](std::shared_ptr<PointCloudT> msg) {
      try {
        pub_point_cloud_->publish(toRosMsg(*msg, frame_id_));
      } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Dropping invalid point cloud: %s", error.what());
      }
    });
  }
  if (publish_packets_) {
    source.regPacketCallback([this](const robosense::lidar::Packet& packet) {
      try {
        pub_packet_->publish(toRosMsg(packet, frame_id_));
      } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Dropping invalid packet: %s", error.what());
      }
    });
  }
  if (publish_imu_) {
    source.regImuDataCallback(
        [this](const std::shared_ptr<robosense::lidar::ImuData>& data) {
          try {
            pub_imu_->publish(toRosMsg(data, frame_id_));
          } catch (const std::exception& error) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "Dropping invalid IMU data: %s", error.what());
          }
        });
  }
}

void LidarNode::registerCallbacks(SourcePacketRos& source)
{
  if (publish_point_cloud_) {
    source.regPointCloudCallback([this](std::shared_ptr<PointCloudT> msg) {
      try {
        pub_point_cloud_->publish(toRosMsg(*msg, frame_id_));
      } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Dropping invalid point cloud: %s", error.what());
      }
    });
  }
  if (publish_packets_) {
    source.regPacketCallback([this](const robosense::lidar::Packet& packet) {
      try {
        pub_packet_->publish(toRosMsg(packet, frame_id_));
      } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Dropping invalid packet: %s", error.what());
      }
    });
  }
  if (publish_imu_) {
    source.regImuDataCallback(
        [this](const std::shared_ptr<robosense::lidar::ImuData>& data) {
          try {
            pub_imu_->publish(toRosMsg(data, frame_id_));
          } catch (const std::exception& error) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "Dropping invalid IMU data: %s", error.what());
          }
        });
  }
}

void LidarNode::initSource()
{
  if (msg_source_ == 2) {
    auto param = buildDriverParam(robosense::lidar::InputType::RAW_PACKET);
    source_packet_ros_ = std::make_unique<SourcePacketRos>();
    if (!source_packet_ros_->init(
            param, ros_recv_packet_topic_, packet_queue_depth_, publish_imu_,
            publish_packets_)) {
      throw std::runtime_error("failed to initialize ROS packet source");
    }
    registerCallbacks(*source_packet_ros_);
    source_packet_ros_->start();
    RCLCPP_INFO(this->get_logger(), "Lidar source started in ROS packet mode");
    return;
  }

  const auto input_type = msg_source_ == 1
      ? robosense::lidar::InputType::ONLINE_LIDAR
      : robosense::lidar::InputType::PCAP_FILE;
  source_driver_ = std::make_unique<SourceDriver>();
  if (!source_driver_->init(
          buildDriverParam(input_type), publish_imu_, publish_packets_)) {
    throw std::runtime_error(
        msg_source_ == 1 ? "failed to initialize online lidar source"
                         : "failed to initialize PCAP source");
  }
  registerCallbacks(*source_driver_);
  source_driver_->start();
  RCLCPP_INFO(
      this->get_logger(), "Lidar source started in %s mode",
      msg_source_ == 1 ? "online" : "PCAP");
}

}  // namespace sentry_hardware

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<sentry_hardware::LidarNode>();
    rclcpp::spin(node);
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("lidar_node"), "Startup failed: %s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
