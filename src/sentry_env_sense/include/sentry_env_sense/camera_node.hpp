#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <opencv2/videoio.hpp>
#include <opencv2/core.hpp>

#include <vector>
#include <thread>
#include <atomic>
#include <string>

namespace sentry_env_sense
{

class CameraNode : public rclcpp::Node
{
public:
  explicit CameraNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~CameraNode() override;

private:
  struct Camera
  {
    int index;
    cv::VideoCapture cap;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub;
    sensor_msgs::msg::CameraInfo info_msg;
    bool publish_info = false;
    std::thread thread;
    std::atomic<bool> running{false};
  };

  void spin(size_t cam_idx);
  bool loadCalibration(const std::string & yaml_path, sensor_msgs::msg::CameraInfo & info);

  std::vector<std::unique_ptr<Camera>> cameras_;
  int width_ = 1280;
  int height_ = 720;
  int fps_ = 15;
};

}  // namespace sentry_env_sense
