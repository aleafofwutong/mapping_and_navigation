// Copyright (c) 2026 TsingYun RoboMaster
// 在线雷达 / PCAP 回放驱动包装器

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <iostream>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

#include <rs_driver/api/lidar_driver.hpp>
#include <rs_driver/msg/imu_data_msg.hpp>
#include <rs_driver/msg/packet.hpp>
#include <rs_driver/msg/point_cloud_msg.hpp>
#include <rs_driver/utility/sync_queue.hpp>

namespace sentry_hardware {

using PointXYZIRT = ::PointXYZIRT;
using PointCloudT = ::PointCloudT<PointXYZIRT>;
using PointCloudPtr = std::shared_ptr<PointCloudT>;
using LidarDriver = robosense::lidar::LidarDriver<PointCloudT>;

class SourceDriver {
public:
  using PointCloudCallback = std::function<void(std::shared_ptr<PointCloudT>)>;
  using PacketCallback = std::function<void(const robosense::lidar::Packet&)>;
  using ImuDataCallback =
      std::function<void(const std::shared_ptr<robosense::lidar::ImuData>&)>;

  SourceDriver() = default;
  virtual ~SourceDriver();

  bool init(
      const robosense::lidar::RSDriverParam& param, bool enable_imu,
      bool enable_packets = false);
  void start();
  void stop();

  void decodePacket(const robosense::lidar::Packet& pkt);

  void regPointCloudCallback(PointCloudCallback cb);
  void regPacketCallback(PacketCallback cb);
  void regImuDataCallback(ImuDataCallback cb);

protected:
  std::shared_ptr<PointCloudT> getPointCloud();
  void putPointCloud(std::shared_ptr<PointCloudT> msg);
  std::shared_ptr<robosense::lidar::ImuData> getImuData();
  void putImuData(const std::shared_ptr<robosense::lidar::ImuData>& msg);
  void putPacket(const robosense::lidar::Packet& pkt);
  void putException(const robosense::lidar::Error& err);

  void processPointCloud();
  void processImuData();
  void sendPointCloud(std::shared_ptr<PointCloudT> msg);
  void sendPacket(const robosense::lidar::Packet& pkt);
  void sendImuData(const std::shared_ptr<robosense::lidar::ImuData>& data);
  static void reportDrop(const char* stream, uint64_t count);

  static constexpr std::size_t kCloudQueueCapacity = 4;
  static constexpr std::size_t kImuQueueCapacity = 32;

  std::shared_ptr<LidarDriver> driver_ptr_;
  std::atomic<bool> to_exit_process_{false};
  bool enable_imu_{false};
  bool initialized_{false};
  bool started_{false};

  robosense::lidar::SyncQueue<std::shared_ptr<PointCloudT>, kCloudQueueCapacity>
      free_point_cloud_queue_;
  robosense::lidar::SyncQueue<std::shared_ptr<PointCloudT>, kCloudQueueCapacity>
      point_cloud_queue_;
  std::thread point_cloud_process_thread_;

  robosense::lidar::SyncQueue<
      std::shared_ptr<robosense::lidar::ImuData>, kImuQueueCapacity>
      free_imu_data_queue_;
  robosense::lidar::SyncQueue<
      std::shared_ptr<robosense::lidar::ImuData>, kImuQueueCapacity>
      imu_data_queue_;
  std::thread imu_data_process_thread_;

  std::atomic<uint64_t> dropped_point_clouds_{0};
  std::atomic<uint64_t> dropped_imu_data_{0};

  std::vector<PointCloudCallback> pc_cb_vec_;
  std::vector<PacketCallback> pkt_cb_vec_;
  std::vector<ImuDataCallback> imu_cb_vec_;
};

inline SourceDriver::~SourceDriver()
{
  stop();
}

inline bool SourceDriver::init(
    const robosense::lidar::RSDriverParam& param, bool enable_imu,
    bool enable_packets)
{
  if (initialized_) {
    return true;
  }

  enable_imu_ = enable_imu;
  to_exit_process_.store(false, std::memory_order_release);
  free_point_cloud_queue_.clear();
  point_cloud_queue_.clear();
  free_imu_data_queue_.clear();
  imu_data_queue_.clear();

  // SyncQueue reserves one slot to distinguish full from empty.
  for (std::size_t i = 0; i + 1 < kCloudQueueCapacity; ++i) {
    if (free_point_cloud_queue_.push(std::make_shared<PointCloudT>()) ==
        static_cast<std::size_t>(-1)) {
      return false;
    }
  }
  if (enable_imu_) {
    for (std::size_t i = 0; i + 1 < kImuQueueCapacity; ++i) {
      if (free_imu_data_queue_.push(
              std::make_shared<robosense::lidar::ImuData>()) ==
          static_cast<std::size_t>(-1)) {
        return false;
      }
    }
  }

  driver_ptr_ = std::make_shared<LidarDriver>();
  driver_ptr_->regPointCloudCallback(
      std::bind(&SourceDriver::getPointCloud, this),
      std::bind(&SourceDriver::putPointCloud, this, std::placeholders::_1));
  driver_ptr_->regExceptionCallback(
      std::bind(&SourceDriver::putException, this, std::placeholders::_1));

#ifdef ENABLE_IMU_DATA_PARSE
  if (enable_imu_) {
    driver_ptr_->regImuDataCallback(
        std::bind(&SourceDriver::getImuData, this),
        std::bind(&SourceDriver::putImuData, this, std::placeholders::_1));
  }
#else
  if (enable_imu_) {
    std::cerr << "[RS ERROR] IMU publication requested, but IMU parsing is disabled"
              << std::endl;
    driver_ptr_.reset();
    return false;
  }
#endif

  if (enable_packets) {
    driver_ptr_->regPacketCallback(
        std::bind(&SourceDriver::putPacket, this, std::placeholders::_1));
  }

  if (!driver_ptr_->init(param)) {
    // No wrapper processing thread exists yet, so failure cleanup cannot leak it.
    driver_ptr_->stop();
    driver_ptr_.reset();
    free_point_cloud_queue_.clear();
    free_imu_data_queue_.clear();
    return false;
  }

  initialized_ = true;
  return true;
}

inline void SourceDriver::decodePacket(const robosense::lidar::Packet& pkt)
{
  if (!initialized_ || !driver_ptr_) {
    throw std::runtime_error("SourceDriver is not initialized");
  }
  driver_ptr_->decodePacket(pkt);
}

inline void SourceDriver::start()
{
  if (!initialized_ || !driver_ptr_) {
    throw std::runtime_error("cannot start an uninitialized SourceDriver");
  }
  if (started_) {
    return;
  }

  to_exit_process_.store(false, std::memory_order_release);
  try {
    point_cloud_process_thread_ =
        std::thread(&SourceDriver::processPointCloud, this);
#ifdef ENABLE_IMU_DATA_PARSE
    if (enable_imu_) {
      imu_data_process_thread_ = std::thread(&SourceDriver::processImuData, this);
    }
#endif
    driver_ptr_->start();
    started_ = true;
  } catch (...) {
    if (driver_ptr_) {
      driver_ptr_->stop();
    }
    to_exit_process_.store(true, std::memory_order_release);
    if (point_cloud_process_thread_.joinable()) {
      point_cloud_process_thread_.join();
    }
    if (imu_data_process_thread_.joinable()) {
      imu_data_process_thread_.join();
    }
    throw;
  }
}

inline void SourceDriver::stop()
{
  if (driver_ptr_) {
    driver_ptr_->stop();
  }
  to_exit_process_.store(true, std::memory_order_release);

  if (point_cloud_process_thread_.joinable()) {
    point_cloud_process_thread_.join();
  }
  if (imu_data_process_thread_.joinable()) {
    imu_data_process_thread_.join();
  }
  started_ = false;
}

inline void SourceDriver::regPointCloudCallback(PointCloudCallback cb)
{
  pc_cb_vec_.emplace_back(std::move(cb));
}

inline void SourceDriver::regPacketCallback(PacketCallback cb)
{
  pkt_cb_vec_.emplace_back(std::move(cb));
}

inline void SourceDriver::regImuDataCallback(ImuDataCallback cb)
{
  imu_cb_vec_.emplace_back(std::move(cb));
}

inline std::shared_ptr<PointCloudT> SourceDriver::getPointCloud()
{
  // The pool is prefilled and bounded; never allocate on producer pressure.
  return free_point_cloud_queue_.pop();
}

inline void SourceDriver::putPointCloud(std::shared_ptr<PointCloudT> msg)
{
  if (point_cloud_queue_.push(msg) == static_cast<std::size_t>(-1)) {
    const auto count = dropped_point_clouds_.fetch_add(1) + 1;
    reportDrop("point cloud", count);
    // Return the dropped buffer directly so the decoder cannot starve its pool.
    if (free_point_cloud_queue_.push(msg) == static_cast<std::size_t>(-1)) {
      std::cerr << "[RS ERROR] point cloud free queue unexpectedly full" << std::endl;
    }
  }
}

inline std::shared_ptr<robosense::lidar::ImuData> SourceDriver::getImuData()
{
  return free_imu_data_queue_.pop();
}

inline void SourceDriver::putImuData(
    const std::shared_ptr<robosense::lidar::ImuData>& msg)
{
  if (imu_data_queue_.push(msg) == static_cast<std::size_t>(-1)) {
    const auto count = dropped_imu_data_.fetch_add(1) + 1;
    reportDrop("IMU", count);
    if (free_imu_data_queue_.push(msg) == static_cast<std::size_t>(-1)) {
      std::cerr << "[RS ERROR] IMU free queue unexpectedly full" << std::endl;
    }
  }
}

inline void SourceDriver::putPacket(const robosense::lidar::Packet& pkt)
{
  sendPacket(pkt);
}

inline void SourceDriver::putException(const robosense::lidar::Error& err)
{
  switch (err.error_code_type) {
    case robosense::lidar::ErrCodeType::INFO_CODE:
      std::cerr << "[RS INFO] " << err.toString() << std::endl;
      break;
    case robosense::lidar::ErrCodeType::WARNING_CODE:
      std::cerr << "[RS WARN] " << err.toString() << std::endl;
      break;
    case robosense::lidar::ErrCodeType::ERROR_CODE:
      std::cerr << "[RS ERROR] " << err.toString() << std::endl;
      break;
  }
}

inline void SourceDriver::processPointCloud()
{
  while (!to_exit_process_.load(std::memory_order_acquire)) {
    auto msg = point_cloud_queue_.popWait(100000);
    if (!msg) {
      continue;
    }
    try {
      sendPointCloud(msg);
    } catch (const std::exception& error) {
      std::cerr << "[RS WARN] point cloud callback failed: " << error.what()
                << std::endl;
    } catch (...) {
      std::cerr << "[RS WARN] point cloud callback failed with unknown exception"
                << std::endl;
    }
    if (free_point_cloud_queue_.push(msg) == static_cast<std::size_t>(-1)) {
      std::cerr << "[RS ERROR] point cloud free queue unexpectedly full" << std::endl;
    }
  }
}

inline void SourceDriver::processImuData()
{
  while (!to_exit_process_.load(std::memory_order_acquire)) {
    auto msg = imu_data_queue_.popWait(100000);
    if (!msg) {
      continue;
    }
    try {
      sendImuData(msg);
    } catch (const std::exception& error) {
      std::cerr << "[RS WARN] IMU callback failed: " << error.what() << std::endl;
    } catch (...) {
      std::cerr << "[RS WARN] IMU callback failed with unknown exception" << std::endl;
    }
    if (free_imu_data_queue_.push(msg) == static_cast<std::size_t>(-1)) {
      std::cerr << "[RS ERROR] IMU free queue unexpectedly full" << std::endl;
    }
  }
}

inline void SourceDriver::sendPointCloud(std::shared_ptr<PointCloudT> msg)
{
  for (auto& cb : pc_cb_vec_) {
    cb(msg);
  }
}

inline void SourceDriver::sendPacket(const robosense::lidar::Packet& pkt)
{
  for (auto& cb : pkt_cb_vec_) {
    cb(pkt);
  }
}

inline void SourceDriver::sendImuData(
    const std::shared_ptr<robosense::lidar::ImuData>& data)
{
  for (auto& cb : imu_cb_vec_) {
    cb(data);
  }
}

inline void SourceDriver::reportDrop(const char* stream, uint64_t count)
{
  if (count == 1 || count % 100 == 0) {
    std::cerr << "[RS WARN] dropped " << stream << " messages: " << count
              << std::endl;
  }
}

}  // namespace sentry_hardware
