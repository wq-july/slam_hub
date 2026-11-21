#pragma once
#include <Eigen/Core>
#include <nav_msgs/msg/odometry.hpp>
#include <msfslam/msg/gnss_pvt.hpp>
#include <msfslam/msg/obd_speed.hpp>
#include <msfslam/msg/wheel_encoder.hpp>
#include <msfslam/msg/navinst_gps_fix.hpp>
#include <msfslam/msg/navinst_reference.hpp>
#include <memory>
#include <array>
#include <atomic>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace SLAM::Localization {
class LocSystem;
class MSFNode : public rclcpp::Node {
public:
  explicit MSFNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~MSFNode() override;

private:
  enum class Input : size_t { Imu, Wheel, Image, PointCloud, Gnss, Reference, Count };
  struct InputStatus {
    std::string topic;
    std::atomic<uint64_t> timestamp_ns{0};
    std::atomic<int64_t> received_steady_ns{0};
  };
  void MarkReceived(Input input, uint64_t timestamp_ns = 0);
  void PrintInputStatus();
  void SetImu(sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void SetOdom(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void SetObd(msfslam::msg::ObdSpeed::ConstSharedPtr msg);
  void SetWheelEncoder(msfslam::msg::WheelEncoder::ConstSharedPtr msg);
  void SetNavinstGnss(msfslam::msg::NavinstGpsFix::ConstSharedPtr msg);
  void SetReference(msfslam::msg::NavinstReference::ConstSharedPtr msg);
  void SetImage(sensor_msgs::msg::Image::ConstSharedPtr msg);
  void SetCompressedImage(sensor_msgs::msg::CompressedImage::ConstSharedPtr msg);
  void SetGnss(sensor_msgs::msg::NavSatFix::ConstSharedPtr msg);
  void SetGnssPvt(msfslam::msg::GnssPvt::ConstSharedPtr msg);
  void SetPointCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  bool gnss_ublox_ = false;
  bool gnss_track_from_east_ = false;
  int64_t gnss_time_offset_ns_ = 0;
  double imu_acceleration_scale_ = 1.0;
  Eigen::Matrix3d imu_to_body_rotation_ = Eigen::Matrix3d::Identity();
  std::string lidar_time_field_;
  double lidar_time_scale_ = 1e-9;
  // SDK entry point.
  std::unique_ptr<LocSystem> loc_system_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<msfslam::msg::ObdSpeed>::SharedPtr obd_sub_;
  rclcpp::Subscription<msfslam::msg::WheelEncoder>::SharedPtr wheel_encoder_sub_;
  rclcpp::Subscription<msfslam::msg::NavinstGpsFix>::SharedPtr navinst_gnss_sub_;
  rclcpp::Subscription<msfslam::msg::NavinstReference>::SharedPtr reference_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_sub_;
  rclcpp::Subscription<msfslam::msg::GnssPvt>::SharedPtr gnss_pvt_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  // 每个传感器一个独立回调组：配合 MultiThreadedExecutor 实现跨线程调度，
  // 单路传感器阻塞时只占用该组工作线，不影响其余传感器回调。
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  rclcpp::CallbackGroup::SharedPtr odom_group_;
  rclcpp::CallbackGroup::SharedPtr image_group_;
  rclcpp::CallbackGroup::SharedPtr lidar_group_;
  rclcpp::CallbackGroup::SharedPtr gnss_group_;
  rclcpp::CallbackGroup::SharedPtr reference_group_;
  std::array<InputStatus, static_cast<size_t>(Input::Count)> input_status_;
  std::atomic<uint64_t> first_imu_ns_{0};
  rclcpp::TimerBase::SharedPtr status_timer_;
};
} // namespace SLAM::Localization
