#include "msf_node.h"
#include "modules/system/localization_system.h"
#include "adapter.hpp"
#include "common/config/config_loader.hpp"
#include "modules/system/visualizer/visualizer.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cstdint>
#include <functional>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <glog/logging.h>

namespace SLAM::Localization {
namespace {
constexpr const char* kInputNames[] = {"IMU", "轮速", "图像", "LiDAR", "GNSS", "INS/真值"};
int64_t SteadyNowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

MSFNode::~MSFNode() = default;

MSFNode::MSFNode(const rclcpp::NodeOptions &options) : Node("msfslam", options) {
  const auto share = ament_index_cpp::get_package_share_directory("msfslam");
  const auto config_path =
      declare_parameter<std::string>("config_path", share + "/config/localization.yaml");
  const auto config = LoadConfig(config_path);
  loc_system_ = std::make_unique<LocSystem>(config);
  gnss_ublox_ = config.gnss_ublox;
  gnss_track_from_east_ = config.gnss_track_from_east;
  gnss_time_offset_ns_ = config.gnss_time_offset_ns;
  imu_acceleration_scale_ = config.imu_acceleration_scale;
  imu_to_body_rotation_ = config.imu_to_body.rotation();
  lidar_time_field_ = config.lidar_time_field;
  lidar_time_scale_ = config.lidar_time_scale;
  const auto imu_topic = declare_parameter<std::string>("imu_topic", config.topics.imu);
  const auto odom_topic = declare_parameter<std::string>("odom_topic", config.topics.odom);
  const auto image_topic = declare_parameter<std::string>("image_topic", config.topics.image);
  const auto lidar_topic = declare_parameter<std::string>("lidar_topic", config.topics.lidar);
  const auto gnss_topic = declare_parameter<std::string>("gnss_topic", config.topics.gnss);
  // 回调组隔离：每个传感器订阅挂到独立回调组，由 MultiThreadedExecutor 跨线程
  // 调度，避免某一传感器阻塞影响其余回调（单线程执行器下阻塞会拖累整个系统）。
  imu_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  odom_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  image_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  lidar_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  gnss_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  reference_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto add_sub = [&](auto group) {
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = group;
    return opts;
  };
  auto imu_opts = add_sub(imu_group_);
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS().keep_last(100),
      std::bind(&MSFNode::SetImu, this, std::placeholders::_1), imu_opts);
  auto odom_opts = add_sub(odom_group_);
  if (config.wheel_format == "navinst_obd") {
    obd_sub_ = create_subscription<msfslam::msg::ObdSpeed>(
        odom_topic, rclcpp::SensorDataQoS().keep_last(100),
        std::bind(&MSFNode::SetObd, this, std::placeholders::_1), odom_opts);
  } else if (config.wheel_format == "wheel_encoder") {
    wheel_encoder_sub_ = create_subscription<msfslam::msg::WheelEncoder>(
        odom_topic, rclcpp::SensorDataQoS().keep_last(100),
        std::bind(&MSFNode::SetWheelEncoder, this, std::placeholders::_1), odom_opts);
  } else {
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SensorDataQoS().keep_last(50),
        std::bind(&MSFNode::SetOdom, this, std::placeholders::_1), odom_opts);
  }
  const auto reference_topic = declare_parameter<std::string>("reference_topic", config.topics.reference);
  if (!reference_topic.empty())
    reference_sub_ = create_subscription<msfslam::msg::NavinstReference>(
        reference_topic, rclcpp::SensorDataQoS().keep_last(100),
        std::bind(&MSFNode::SetReference, this, std::placeholders::_1), add_sub(reference_group_));
  if (declare_parameter<bool>("enable_image", config.enable_image)) {
    auto opts = add_sub(image_group_);
    if (declare_parameter<bool>("image_compressed", config.image_compressed)) {
      compressed_image_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
          image_topic, rclcpp::SensorDataQoS().keep_last(1),
          std::bind(&MSFNode::SetCompressedImage, this, std::placeholders::_1), opts);
    } else {
      image_sub_ = create_subscription<sensor_msgs::msg::Image>(
          image_topic, rclcpp::SensorDataQoS().keep_last(1),
          std::bind(&MSFNode::SetImage, this, std::placeholders::_1), opts);
    }
  }
  if (declare_parameter<bool>("enable_lidar", config.enable_lidar)) {
    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic, rclcpp::SensorDataQoS().keep_last(1),
        std::bind(&MSFNode::SetPointCloud, this, std::placeholders::_1), add_sub(lidar_group_));
  }
  if (declare_parameter<bool>("enable_gnss", config.enable_gnss)) {
    if (config.gnss_format == "navinst_gps_fix") {
      navinst_gnss_sub_ = create_subscription<msfslam::msg::NavinstGpsFix>(
          gnss_topic, rclcpp::SensorDataQoS().keep_last(100),
          std::bind(&MSFNode::SetNavinstGnss, this, std::placeholders::_1), add_sub(gnss_group_));
    } else if (config.gnss_format == "ublox_pvt") {
      gnss_pvt_sub_ = create_subscription<msfslam::msg::GnssPvt>(
          gnss_topic, rclcpp::SensorDataQoS().keep_last(50),
          std::bind(&MSFNode::SetGnssPvt, this, std::placeholders::_1), add_sub(gnss_group_));
    } else {
      gnss_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
          gnss_topic, rclcpp::SensorDataQoS().keep_last(50),
          std::bind(&MSFNode::SetGnss, this, std::placeholders::_1), add_sub(gnss_group_));
    }
  }
  if (!gnss_sub_ && !gnss_pvt_sub_ && !navinst_gnss_sub_)
    LOG(WARNING) << "GNSS input disabled; GNSS-only initialization will remain waiting";
  input_status_[size_t(Input::Imu)].topic = imu_topic;
  input_status_[size_t(Input::Wheel)].topic = odom_topic;
  if (image_sub_ || compressed_image_sub_) input_status_[size_t(Input::Image)].topic = image_topic;
  if (lidar_sub_) input_status_[size_t(Input::PointCloud)].topic = lidar_topic;
  if (gnss_sub_ || gnss_pvt_sub_ || navinst_gnss_sub_) input_status_[size_t(Input::Gnss)].topic = gnss_topic;
  if (reference_sub_) input_status_[size_t(Input::Reference)].topic = reference_topic;
  const double status_period = declare_parameter<double>("status_period_s", 5.0);
  if (!std::isfinite(status_period) || status_period < 0 ||
      (status_period > 0 && (status_period < 0.1 || status_period > 3600)))
    throw std::runtime_error("status_period_s must be 0 (disabled) or between 0.1 and 3600 seconds");
  if (status_period > 0)
    status_timer_ = create_wall_timer(std::chrono::duration<double>(status_period),
                                     std::bind(&MSFNode::PrintInputStatus, this));
  LOG(INFO) << "[READY] 节点就绪，等待播包。config=" << config_path;
  for (size_t i = 0; i < input_status_.size(); ++i)
    if (!input_status_[i].topic.empty())
      LOG(INFO) << "[SUB] " << kInputNames[i] << " <- " << input_status_[i].topic;
}

void MSFNode::MarkReceived(Input input, uint64_t timestamp_ns) {
  auto& status = input_status_[size_t(input)];
  if (timestamp_ns) {
    status.timestamp_ns.store(timestamp_ns);
    if (input == Input::Imu) {
      uint64_t empty = 0;
      first_imu_ns_.compare_exchange_strong(empty, timestamp_ns);
    }
  }
  if (!status.received_steady_ns.exchange(SteadyNowNs()))
    LOG(INFO) << "[RX] 首次收到 " << kInputNames[size_t(input)] << " <- " << status.topic
              << "，timestamp_ns=" << timestamp_ns;
}

void MSFNode::PrintInputStatus() {
  const auto wall_now = SteadyNowNs();
  std::ostringstream text;
  text << std::fixed << std::setprecision(1) << "[STATUS] ";
  for (size_t i = 0; i < input_status_.size(); ++i) {
    const auto& input = input_status_[i];
    if (input.topic.empty()) continue;
    const auto received = input.received_steady_ns.load();
    text << kInputNames[i] << '=';
    if (received) text << std::max(0.0, (wall_now - received) * 1e-9) << "s前";
    else text << "未收到";
    text << " | ";
  }
  const auto latest = input_status_[size_t(Input::Imu)].timestamp_ns.load();
  const auto first = first_imu_ns_.load();
  if (first && latest >= first) text << "IMU进度=" << (latest-first)*1e-9 << "s | ";
  auto state = loc_system_->state();
  const bool enu_state = state.has_value();
  if (!state) state = loc_system_->BootstrapState();
  if (state) {
    text << (enu_state ? "ENU ESKF 时间=" : "ENU 种子时间（待联合初始化）=")
         << std::setprecision(3) << state->timestamp_*1e-9;
    if (latest >= state->timestamp_)
      text << "，落后IMU=" << (latest-state->timestamp_)*1e-9 << "s";
  } else text << "ESKF=等待初始化/观测";
  const auto visual = loc_system_->visualization_status();
  text << " | Rerun=" << (!visual.requested ? "关闭" :
                           visual.failed ? "失败" :
                           visual.running ? "运行" : "停止")
       << " batches=" << visual.batches
       << " flush_timeouts=" << visual.flush_timeouts
       << " dropped=" << visual.dropped;
  LOG(INFO) << text.str();
}

void MSFNode::SetImu(sensor_msgs::msg::Imu::ConstSharedPtr msg) {
  MarkReceived(Input::Imu, adapter::Timestamp(msg->header.stamp).value_or(0));
  const auto received = now().nanoseconds();
  const auto data = adapter::ToImu(*msg, received < 0 ? 0 : static_cast<uint64_t>(received),
                                  imu_acceleration_scale_, imu_to_body_rotation_);
  if (!data || !loc_system_->SetImu(*data)) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped invalid or out-of-order IMU sample";
  }
}

void MSFNode::SetOdom(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  MarkReceived(Input::Wheel, adapter::Timestamp(msg->header.stamp).value_or(0));
  const auto received = now().nanoseconds();
  const auto data = adapter::ToCan(*msg, received < 0 ? 0 : static_cast<uint64_t>(received));
  if (!data || !loc_system_->SetCan(*data)) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped invalid, duplicate or expired odometry sample";
  }
}

void MSFNode::SetObd(msfslam::msg::ObdSpeed::ConstSharedPtr msg) {
  MarkReceived(Input::Wheel, adapter::Timestamp(msg->header.stamp).value_or(0));
  const auto received = now().nanoseconds();
  const auto data = adapter::ToCan(*msg, received < 0 ? 0 : uint64_t(received));
  if (!data || !loc_system_->SetCan(*data)) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped invalid, duplicate or expired OBD speed";
  }
}

void MSFNode::SetWheelEncoder(msfslam::msg::WheelEncoder::ConstSharedPtr msg) {
  MarkReceived(Input::Wheel, adapter::Timestamp(msg->header.stamp).value_or(0));
  const auto received = now().nanoseconds();
  const auto data = adapter::ToCan(*msg, received < 0 ? 0 : uint64_t(received));
  if (!data || !loc_system_->SetCan(*data)) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped invalid, duplicate or expired wheel encoder";
  }
}

void MSFNode::SetNavinstGnss(msfslam::msg::NavinstGpsFix::ConstSharedPtr msg) {
  MarkReceived(Input::Gnss, adapter::Timestamp(msg->header.stamp).value_or(0));
  const auto received = now().nanoseconds();
  const auto data = adapter::ToGnss(*msg, received < 0 ? 0 : uint64_t(received),
                                   gnss_time_offset_ns_, gnss_track_from_east_);
  if (!data || !loc_system_->SetGnss(*data)) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped malformed or out-of-order NavINST GPSFix";
  }
}

void MSFNode::SetReference(msfslam::msg::NavinstReference::ConstSharedPtr msg) {
  MarkReceived(Input::Reference, adapter::Timestamp(msg->header.stamp).value_or(0));
  auto data = adapter::ToReference(*msg);
  if (!data) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped invalid NavINST reference";
    return;
  }
  loc_system_->SetReference(std::move(*data));
}

void MSFNode::SetImage(sensor_msgs::msg::Image::ConstSharedPtr msg) {
  MarkReceived(Input::Image, adapter::Timestamp(msg->header.stamp).value_or(0));
  const auto received = now().nanoseconds();
  auto data = adapter::ToImage(*msg, received < 0 ? 0 : uint64_t(received));
  if (!data) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped invalid image";
    return;
  }
  loc_system_->SetImage(std::move(*data));
}

void MSFNode::SetCompressedImage(sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
  MarkReceived(Input::Image, adapter::Timestamp(msg->header.stamp).value_or(0));
  const auto received = now().nanoseconds();
  auto data = adapter::ToImage(*msg, received < 0 ? 0 : uint64_t(received));
  if (!data) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped invalid compressed image";
    return;
  }
  loc_system_->SetImage(std::move(*data));
}

void MSFNode::SetGnss(sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
  MarkReceived(Input::Gnss, adapter::Timestamp(msg->header.stamp).value_or(0));
  const auto received = now().nanoseconds();
  const auto data = adapter::ToGnss(*msg, received < 0 ? 0 : uint64_t(received),
                                   gnss_ublox_, gnss_time_offset_ns_);
  if (!data || !loc_system_->SetGnss(*data)) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped invalid GNSS fix";
  }
}

void MSFNode::SetGnssPvt(msfslam::msg::GnssPvt::ConstSharedPtr msg) {
  const auto received = now().nanoseconds();
  const auto data = adapter::ToGnss(*msg, received < 0 ? 0 : uint64_t(received),
                                   gnss_time_offset_ns_);
  MarkReceived(Input::Gnss, data ? data->measurement_time : 0);
  if (!data || !loc_system_->SetGnss(*data)) {
    LOG_EVERY_T(WARNING, 2.0) << "Dropped malformed or out-of-order GNSS PVT";
  }
}

void MSFNode::SetPointCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  MarkReceived(Input::PointCloud, adapter::Timestamp(msg->header.stamp).value_or(0));
  const auto received = now().nanoseconds();
  auto data = adapter::ToPointCloud(*msg, received < 0 ? 0 : uint64_t(received),
                              lidar_time_field_, lidar_time_scale_);
  if (!data || !loc_system_->SetPointCloud(std::move(*data))) {
    LOG_EVERY_T(WARNING, 2.0)
        << "Dropped invalid, out-of-order or over-capacity point cloud";
  }
}
} // namespace SLAM::Localization
