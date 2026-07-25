#include "sentry_env_sense/camera_node.hpp"

#include <cv_bridge/cv_bridge.h>
#include <camera_calibration_parsers/parse_yml.hpp>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>

#include <memory>

namespace
{

/// Set V4L2 frame interval via VIDIOC_S_PARM ioctl.
/// OpenCV's CAP_PROP_FPS set() is unreliable for many UVC cameras —
/// this is the only portable way to actually throttle the sensor.
/// Must be called BEFORE cap.open() so the interval is locked in
/// during OpenCV's format negotiation.
bool setV4L2FrameInterval(const std::string & device, int fps)
{
  const int fd = ::open(device.c_str(), O_RDWR);
  if (fd < 0) {
    return false;
  }

  struct v4l2_streamparm parm = {};
  parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

  if (::ioctl(fd, VIDIOC_G_PARM, &parm) < 0) {
    ::close(fd);
    return false;
  }

  if (!(parm.parm.capture.capability & V4L2_CAP_TIMEPERFRAME)) {
    ::close(fd);
    return false;  // device does not support per-frame interval control
  }

  parm.parm.capture.timeperframe.numerator = 1;
  parm.parm.capture.timeperframe.denominator = fps;

  if (::ioctl(fd, VIDIOC_S_PARM, &parm) < 0) {
    ::close(fd);
    return false;
  }

  ::close(fd);
  return true;
}

/// Write a single V4L2 control value via VIDIOC_S_CTRL.
bool setV4L2Ctrl(const std::string & device, uint32_t cid, int32_t value)
{
  const int fd = ::open(device.c_str(), O_RDWR);
  if (fd < 0) {
    return false;
  }

  struct v4l2_control ctrl = {};
  ctrl.id    = cid;
  ctrl.value = value;

  if (::ioctl(fd, VIDIOC_S_CTRL, &ctrl) < 0) {
    ::close(fd);
    return false;
  }

  ::close(fd);
  return true;
}

}  // namespace

namespace sentry_env_sense
{

CameraNode::CameraNode(const rclcpp::NodeOptions & options)
: Node("camera_node", options)
{
  this->declare_parameter("camera_count", 4);
  this->declare_parameter("device_offset", 0);
  this->declare_parameter("width", 1280);
  this->declare_parameter("height", 720);
  this->declare_parameter("fps", 15);
  this->declare_parameter("camera_info_path", "");
  this->declare_parameter("fourcc", "MJPG");

  // --- V4L2 user controls (matching camera defaults from v4l2-ctl --list-ctrls) ---
  this->declare_parameter("v4l2_brightness",            128);
  this->declare_parameter("v4l2_contrast",               32);
  this->declare_parameter("v4l2_saturation",             56);
  this->declare_parameter("v4l2_hue",                     0);
  this->declare_parameter("v4l2_white_balance_auto",    true);
  this->declare_parameter("v4l2_gamma",                 120);
  this->declare_parameter("v4l2_gain",                    4);
  this->declare_parameter("v4l2_power_line_freq",         1);
  this->declare_parameter("v4l2_white_balance_temp",   4000);
  this->declare_parameter("v4l2_sharpness",               2);
  this->declare_parameter("v4l2_backlight_comp",          0);

  // --- V4L2 camera controls ---
  this->declare_parameter("v4l2_auto_exposure",           3);
  this->declare_parameter("v4l2_exposure_absolute",     156);
  this->declare_parameter("v4l2_exposure_dyn_framerate", false);

  const int count  = this->get_parameter("camera_count").as_int();
  const int offset = this->get_parameter("device_offset").as_int();
  width_  = this->get_parameter("width").as_int();
  height_ = this->get_parameter("height").as_int();
  fps_    = this->get_parameter("fps").as_int();
  const std::string info_path = this->get_parameter("camera_info_path").as_string();
  const std::string fourcc_str = this->get_parameter("fourcc").as_string();
  const int req_fourcc = (fourcc_str.size() >= 4)
    ? cv::VideoWriter::fourcc(fourcc_str[0], fourcc_str[1], fourcc_str[2], fourcc_str[3])
    : cv::VideoWriter::fourcc('M', 'J', 'P', 'G');

  // snapshot all V4L2 control overrides
  const int v4l2_brightness            = this->get_parameter("v4l2_brightness").as_int();
  const int v4l2_contrast              = this->get_parameter("v4l2_contrast").as_int();
  const int v4l2_saturation            = this->get_parameter("v4l2_saturation").as_int();
  const int v4l2_hue                   = this->get_parameter("v4l2_hue").as_int();
  const bool v4l2_white_balance_auto   = this->get_parameter("v4l2_white_balance_auto").as_bool();
  const int v4l2_gamma                 = this->get_parameter("v4l2_gamma").as_int();
  const int v4l2_gain                  = this->get_parameter("v4l2_gain").as_int();
  const int v4l2_power_line_freq       = this->get_parameter("v4l2_power_line_freq").as_int();
  const int v4l2_white_balance_temp    = this->get_parameter("v4l2_white_balance_temp").as_int();
  const int v4l2_sharpness             = this->get_parameter("v4l2_sharpness").as_int();
  const int v4l2_backlight_comp        = this->get_parameter("v4l2_backlight_comp").as_int();
  const int v4l2_auto_exposure         = this->get_parameter("v4l2_auto_exposure").as_int();
  const int v4l2_exposure_absolute     = this->get_parameter("v4l2_exposure_absolute").as_int();
  const bool v4l2_exposure_dyn_framerate = this->get_parameter("v4l2_exposure_dyn_framerate").as_bool();

  RCLCPP_INFO(this->get_logger(),
    "camera_node starting | count=%d  resolution=%dx%d  fps=%d  fourcc=%s offset=%d",
    count, width_, height_, fps_, fourcc_str.c_str(), offset);

  // pre-load calibration once
  sensor_msgs::msg::CameraInfo shared_info;
  const bool have_info = !info_path.empty() && loadCalibration(info_path, shared_info);

  cameras_.reserve(count);
  for (int i = 0; i < count; ++i) {
    auto cam = std::make_unique<Camera>();
    cam->index = i;
    // Each DECXIN camera exposes 2 V4L2 interfaces:
    //   index0 = main video stream, index1 = metadata/depth
    // Use i*2 to skip metadata interfaces (0,2,4,6 instead of 0,1,2,3)
    const int dev_idx = offset + i * 2;
    const std::string dev = "/dev/video" + std::to_string(dev_idx);
    const std::string topic_base = "camera_" + std::to_string(i);

    // Set frame rate via V4L2 ioctl BEFORE OpenCV opens the device.
    // CAP_PROP_FPS set() does not reliably work on UVC cameras
    // (the camera would otherwise keep streaming at its native 60 fps,
    //  burning USB bandwidth even if we only read at 15 fps).
    if (!setV4L2FrameInterval(dev, fps_)) {
      RCLCPP_WARN(this->get_logger(),
        "camera_%d: V4L2 frame interval set failed for %s "
        "(camera may run at native rate, check dmesg for bandwidth errors)",
        i, dev.c_str());
    }

    cam->cap.open(dev_idx, cv::CAP_V4L2);
    if (!cam->cap.isOpened()) {
      RCLCPP_ERROR(this->get_logger(), "cannot open %s", dev.c_str());
      continue;
    }

    // Set format — order matters for V4L2: FOURCC → resolution → FPS
    cam->cap.set(cv::CAP_PROP_FOURCC, req_fourcc);
    cam->cap.set(cv::CAP_PROP_FRAME_WIDTH,  width_);
    cam->cap.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    cam->cap.set(cv::CAP_PROP_FPS, fps_);

    // Apply V4L2 controls from YAML (via ioctl — OpenCV set() is spotty here)
    #define TRY_V4L2_CTRL(cid, val) \
      if (!setV4L2Ctrl(dev, (cid), (val))) { \
        RCLCPP_WARN(this->get_logger(), "camera_%d: V4L2 ctrl 0x%08x set failed", i, (cid)); \
      }
    TRY_V4L2_CTRL(V4L2_CID_BRIGHTNESS,            v4l2_brightness)
    TRY_V4L2_CTRL(V4L2_CID_CONTRAST,              v4l2_contrast)
    TRY_V4L2_CTRL(V4L2_CID_SATURATION,            v4l2_saturation)
    TRY_V4L2_CTRL(V4L2_CID_HUE,                   v4l2_hue)
    TRY_V4L2_CTRL(V4L2_CID_AUTO_WHITE_BALANCE,    v4l2_white_balance_auto)
    TRY_V4L2_CTRL(V4L2_CID_GAMMA,                 v4l2_gamma)
    TRY_V4L2_CTRL(V4L2_CID_GAIN,                  v4l2_gain)
    TRY_V4L2_CTRL(V4L2_CID_POWER_LINE_FREQUENCY,  v4l2_power_line_freq)
    TRY_V4L2_CTRL(V4L2_CID_SHARPNESS,             v4l2_sharpness)
    TRY_V4L2_CTRL(V4L2_CID_BACKLIGHT_COMPENSATION, v4l2_backlight_comp)
    TRY_V4L2_CTRL(V4L2_CID_EXPOSURE_AUTO,         v4l2_auto_exposure)
    TRY_V4L2_CTRL(0x009a0903,                     v4l2_exposure_dyn_framerate)
    // These controls are inactive unless their auto counterpart is off:
    if (!v4l2_white_balance_auto) {
      TRY_V4L2_CTRL(V4L2_CID_WHITE_BALANCE_TEMPERATURE, v4l2_white_balance_temp)
    }
    if (v4l2_auto_exposure == 0 || v4l2_auto_exposure == 1) {  // Manual
      TRY_V4L2_CTRL(V4L2_CID_EXPOSURE_ABSOLUTE,     v4l2_exposure_absolute)
    }
    #undef TRY_V4L2_CTRL

    // Read back actual V4L2 parameters to detect cropping / format fallback
    const double act_w = cam->cap.get(cv::CAP_PROP_FRAME_WIDTH);
    const double act_h = cam->cap.get(cv::CAP_PROP_FRAME_HEIGHT);
    const double act_fps = cam->cap.get(cv::CAP_PROP_FPS);
    const int act_fourcc = static_cast<int>(cam->cap.get(cv::CAP_PROP_FOURCC));

    if (static_cast<int>(act_w) != width_ || static_cast<int>(act_h) != height_) {
      RCLCPP_WARN(this->get_logger(),
        "camera_%d CROP detected: requested %dx%d, actual %dx%d",
        i, width_, height_, static_cast<int>(act_w), static_cast<int>(act_h));
    }
    if (act_fourcc != req_fourcc) {
      RCLCPP_WARN(this->get_logger(),
        "camera_%d FORMAT mismatch: requested '%c%c%c%c', actual 0x%08x",
        i, fourcc_str[0], fourcc_str[1], fourcc_str[2], fourcc_str[3], act_fourcc);
    }

    RCLCPP_INFO(this->get_logger(),
      "camera_%d actual: %dx%d @ %.1f fps  fourcc=0x%08x",
      i, static_cast<int>(act_w), static_cast<int>(act_h), act_fps, act_fourcc);

    cam->image_pub = this->create_publisher<sensor_msgs::msg::Image>(
      topic_base + "/image", rclcpp::SensorDataQoS());

    if (have_info) {
      cam->info_msg    = shared_info;
      cam->publish_info = true;
      cam->info_pub = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        topic_base + "/camera_info", rclcpp::SensorDataQoS());
    }

    cam->running = true;
    // Push before spawning thread to avoid race on cameras_[cam_idx]
    const size_t cam_idx = cameras_.size();
    cameras_.push_back(std::move(cam));
    cameras_.back()->thread = std::thread(&CameraNode::spin, this, cam_idx);

    RCLCPP_INFO(this->get_logger(), "camera_%d | %s -> /%s/%s/image",
      i, dev.c_str(), this->get_namespace(), topic_base.c_str());
  }

  RCLCPP_INFO(this->get_logger(), "initialized %zu / %d cameras", cameras_.size(), count);
}

CameraNode::~CameraNode()
{
  for (auto & c : cameras_) {
    c->running = false;
  }
  for (auto & c : cameras_) {
    if (c->thread.joinable()) {
      c->thread.join();
    }
  }
}

void CameraNode::spin(size_t cam_idx)
{
  auto & c = *cameras_[cam_idx];
  rclcpp::WallRate rate(fps_);

  uint32_t seq = 0;
  while (rclcpp::ok() && c.running) {
    cv::Mat frame;
    if (!c.cap.read(frame)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "camera_%d: read failed", c.index);
      rate.sleep();
      continue;
    }

    const auto stamp = this->now();
    const std::string frame_id = "camera_" + std::to_string(c.index);

    // image
    cv_bridge::CvImage cv_img(std_msgs::msg::Header{}, "bgr8", frame);
    cv_img.header.stamp    = stamp;
    cv_img.header.frame_id = frame_id;
    c.image_pub->publish(*cv_img.toImageMsg());

    // camera_info (every 5 s)
    if (c.publish_info && (seq % (fps_ * 5) == 0)) {
      c.info_msg.header.stamp    = stamp;
      c.info_msg.header.frame_id = frame_id;
      c.info_pub->publish(c.info_msg);
    }

    ++seq;
    rate.sleep();
  }
}

bool CameraNode::loadCalibration(const std::string & yaml_path, sensor_msgs::msg::CameraInfo & info)
{
  try {
    std::string camera_name;
    if (camera_calibration_parsers::readCalibrationYml(yaml_path, camera_name, info)) {
      RCLCPP_INFO(this->get_logger(), "loaded calibration from %s", yaml_path.c_str());
      return true;
    }
    RCLCPP_ERROR(this->get_logger(), "parse failed: %s", yaml_path.c_str());
    return false;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "calibration error: %s", e.what());
    return false;
  }
}

}  // namespace sentry_env_sense

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(sentry_env_sense::CameraNode)

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_env_sense::CameraNode>());
  rclcpp::shutdown();
  return 0;
}
