#include <glog/logging.h>

#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <thread>

#include "adapter.hpp"
#include "common/config/config_loader.hpp"
#include "initialization_replay.hpp"
#include "modules/lidar/point_cloud_preprocessor.hpp"
#include "modules/system/localization_system.h"
#include "modules/system/recording/result_recorder.hpp"
using namespace SLAM::Localization;
using namespace SLAM::Localization::adapter;
template <class M>
M Decode(const std::vector<uint8_t>& b) {
  rclcpp::SerializedMessage s(b.size());
  auto& r = s.get_rcl_serialized_message();
  std::memcpy(r.buffer, b.data(), b.size());
  r.buffer_length = b.size();
  M m;
  rclcpp::Serialization<M>{}.deserialize_message(&s, &m);
  return m;
}
int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  if (argc == 3 && std::string(argv[1]) == "--refine-map")
    return ResultRecorder::RefineRecordedMap(argv[2]) ? 0 : 1;
  if (argc == 2 && std::string(argv[1]) == "--check-wheel-encoder") {
    msfslam::msg::WheelEncoder message;
    message.header.stamp.sec = 1;
    if (ToCan(message, 0)) return 1;
    message.has_wheel_pulses = true;
    message.pulse_rl = 65535;
    message.pulse_rr = 4;
    auto pulse = ToCan(message, 0);
    if (!pulse || !pulse->has_wheel_pulses || pulse->has_wheel_speed ||
        pulse->pulse_rl != 65535)
      return 1;
    message.has_wheel_speed = true;
    message.velocity_rl = std::numeric_limits<double>::quiet_NaN();
    if (ToCan(message, 0)) return 1;
    msfslam::msg::ObdSpeed obd;
    obd.header = message.header;
    obd.data = 36.;
    obd.unit = "kph";
    const auto speed = ToCan(obd, 0);
    if (!speed || speed->has_wheel_pulses ||
        std::abs(speed->velocity_rl - 10) > 1e-12)
      return 1;
    std::cout << "ROS wheel encoder presence flags, pulse-only input, invalid "
                 "speed and OBD fallback PASS\n";
    return 0;
  }
  const bool sdk = argc >= 5 && std::string(argv[3]) == "--sdk";
  const bool complete = sdk && argc >= 6 && std::string(argv[5]) == "--full";
  if (argc != 3 && argc != 4 && !sdk) return 2;
  bool wheel_enabled = true;
  bool nhc_enabled = true;
  bool visualization_enabled = true;
  std::size_t init_cloud_stride = 1, raw_cloud_count = 0;
  std::string recording_directory;
  double limit_seconds = std::numeric_limits<double>::infinity();
  double fusion_replay_rate = 0.;
  double replay_rate_start_s = std::numeric_limits<double>::infinity();
  for (int i = 6; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--without-wheel")
      wheel_enabled = false;
    else if (arg == "--without-nhc")
      nhc_enabled = false;
    else if (arg == "--without-visualization")
      visualization_enabled = false;
    else if (arg == "--record" && i + 1 < argc)
      recording_directory = argv[++i];
    else if (arg == "--init-cloud-stride" && i + 1 < argc) {
      init_cloud_stride = std::stoul(argv[++i]);
      if (!init_cloud_stride) return 2;
    } else if (arg == "--fusion-rate" && i + 1 < argc) {
      fusion_replay_rate = std::stod(argv[++i]);
      if (!std::isfinite(fusion_replay_rate) || fusion_replay_rate <= 0) return 2;
    } else if (arg == "--rate-from" && i + 1 < argc) {
      replay_rate_start_s = std::stod(argv[++i]);
      if (!std::isfinite(replay_rate_start_s) || replay_rate_start_s < 0) return 2;
    } else if (arg == "--seconds" && i + 1 < argc) {
      limit_seconds = std::stod(argv[++i]);
      if (!std::isfinite(limit_seconds) || limit_seconds <= 0) return 2;
    } else
      return 2;
  }
  auto config = LoadConfig(argv[1]);
  config.visualization.enabled = sdk && visualization_enabled;
  config.recording.enabled = !recording_directory.empty();
  if (config.recording.enabled)
    config.recording.directory = recording_directory;
  if (!nhc_enabled) config.use_nonholonomic_constraints = false;
  if (sdk) {
    config.visualization.recording_path = argv[4];
    config.visualization.lidar_hz =
        0;  // 检查轨迹和地图，避免媒体文件挤占输出。
    config.visualization.image_hz = 0;
  }
  std::unique_ptr<LocSystem> system;
  if (sdk) system = std::make_unique<LocSystem>(config);
  auto& detector = StationaryDetector::GetInstance();
  if (!system &&
      !detector.Init(config.stationary, config.gravity.At(nullptr).norm()))
    return 3;
  InitializationReplay init(config);
  PointCloudPreprocessor pre(config.point_cloud_preprocess);
  std::ifstream input(argv[2], std::ios::binary);
  bool result = false;
  std::optional<SensorState> sdk_state;
  std::ofstream trace;
  if (complete) {
    trace.open(std::string(argv[4]) + ".states.csv");
    trace << std::setprecision(17)
          << "timestamp_ns,x,y,z,vx,vy,vz,yaw_deg,qx,qy,qz,qw,bgx,bgy,bgz,bax,"
             "bay,baz,yaw_std_deg,gyro_z,wheel_scale,wheel_scale_std,"
             "stationary\n";
  }
  size_t imu_count = 0, cloud_count = 0, gnss_count = 0;
  size_t wheel_count = 0, image_count = 0;
  uint64_t first = 0, last = 0;
  uint64_t fusion_start = 0;
  std::chrono::steady_clock::time_point fusion_wall_start;
  auto begin = std::chrono::steady_clock::now();
  while (input && !result && (!sdk_state || complete)) {
    uint8_t kind;
    uint64_t time, size;
    if (!input.read(reinterpret_cast<char*>(&kind), 1)) break;
    input.read(reinterpret_cast<char*>(&time), 8);
    input.read(reinterpret_cast<char*>(&size), 8);
    if (size > 64 * 1024 * 1024) return 3;
    std::vector<uint8_t> b(size);
    input.read(reinterpret_cast<char*>(b.data()), size);
    if (!input) return 3;
    if (kind == 1) {
      auto m =
          ToImu(Decode<sensor_msgs::msg::Imu>(b), time,
                config.imu_acceleration_scale, config.imu_to_body.linear());
      if (m) {
        if (!first) first = m->meas_ts_ns;
        last = m->meas_ts_ns;
        const double elapsed_s = double(last - first) * 1e-9;
        if (elapsed_s > limit_seconds) break;
        if (fusion_replay_rate > 0. &&
            (sdk_state || elapsed_s >= replay_rate_start_s)) {
          if (!fusion_start) {
            fusion_start = last;
            fusion_wall_start = std::chrono::steady_clock::now();
          }
          std::this_thread::sleep_until(
              fusion_wall_start + std::chrono::duration<double>(
                                      (last - fusion_start) * 1e-9 / fusion_replay_rate));
        }
        if (system)
          system->SetImu(*m);
        else {
          detector.AddImu(*m);
          init.SetImu(*m);
        }
        ++imu_count;
      }
    } else if (kind == 2) {
      auto m = ToGnss(Decode<msfslam::msg::NavinstGpsFix>(b), time,
                      config.gnss_time_offset_ns, config.gnss_track_from_east);
      if (m) {
        if (system)
          system->SetGnss(*m);
        else
          init.SetGnss(*m);
        ++gnss_count;
      }
    } else if (kind == 3) {
      auto m = ToPointCloud(Decode<sensor_msgs::msg::PointCloud2>(b), time,
                            config.lidar_time_field, config.lidar_time_scale);
      if (m) {
        if (system) {
          ++raw_cloud_count;
          // 检查初始化对真实点云缺帧的敏感性；正式运行不丢帧。
          if (!system->WorldAligned() &&
              raw_cloud_count % init_cloud_stride != 0)
            continue;
          system->SetPointCloud(std::move(*m));
          ++cloud_count;
          // 加速回放也保留消费机会，避免无节制灌入先触发队列容量上限。
          if (!fusion_start) {
            for (int retry = 0; retry < 2000; ++retry) {
              auto local = system->BootstrapState();
              if (!local || local->timestamp_ >= last) break;
              std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
          }
          sdk_state = system->state();
          if (sdk_state && complete) {
            const auto& s = sdk_state->nominal_state_;
            const auto r = s.q().toRotationMatrix();
            trace << sdk_state->timestamp_ << ',' << s.p().x() << ','
                  << s.p().y() << ',' << s.p().z() << ',' << s.v().x() << ','
                  << s.v().y() << ',' << s.v().z() << ','
                  << std::atan2(r(1, 0), r(0, 0)) * 180 / std::acos(-1.) << ','
                  << s.q().x() << ',' << s.q().y() << ',' << s.q().z() << ','
                  << s.q().w();
            for (double v :
                 {s.bg().x(), s.bg().y(), s.bg().z(), s.ba().x(), s.ba().y(),
                  s.ba().z(),
                  std::sqrt(std::max(0., sdk_state->covariance_(8, 8))) * 180 /
                      std::acos(-1.),
                  sdk_state->imu_.gyr.z(), s.wheel_scale(),
                  std::sqrt(std::max(0., sdk_state->covariance_(
                                             StateLayout::ErrorWheelScale,
                                             StateLayout::ErrorWheelScale))),
                  system->gnss_diagnostics()
                          .value_or(GnssDiagnostics{})
                          .stationary
                      ? 1.
                      : 0.})
              trace << ',' << v;
            trace << '\n';
          }
        } else {
          pre.PushPointCloud(std::move(*m));
          while (auto c = pre.Pop()) {
            init.SetPointCloud(
                std::make_shared<const PointCloud>(std::move(*c)));
            ++cloud_count;
          }
          result = init.Process();
        }
      }
    } else if (kind == 5 && system && wheel_enabled) {
      if (auto wheel = ToCan(Decode<msfslam::msg::ObdSpeed>(b), time)) {
        system->SetCan(*wheel);
        ++wheel_count;
      }
    } else if (kind == 6) {
      if (b.size() != sizeof(uint64_t)) return 3;
      uint64_t timestamp;
      std::memcpy(&timestamp, b.data(), sizeof(timestamp));
      if (system) {
        Image image;
        image.meas_ts_ns = timestamp;
        image.data = cv::Mat::zeros(1, 1, CV_8UC3);
        system->SetImage(std::move(image));
      } else {
        pre.PushImageTimestamp(timestamp);
      }
      ++image_count;
    } else if (kind == 4 && system) {
      if (auto reference =
              ToReference(Decode<msfslam::msg::NavinstReference>(b)))
        system->SetReference(*reference);
    }
  }
  auto local = system ? system->BootstrapState() : init.BootstrapState();
  std::cout << "imu=" << imu_count << " clouds=" << cloud_count
            << " gnss=" << gnss_count << " wheel=" << wheel_count
            << " image_timestamps=" << image_count
            << " seconds=" << (last - first) * 1e-9 << " wall="
            << std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                             begin)
                   .count()
            << " local=" << bool(local)
            << " world=" << bool(result || sdk_state) << '\n';
  if (complete && wheel_enabled && wheel_count == 0)
    LOG(WARNING) << "回灌夹具未含轮速，结果未覆盖真实轮速/NHC 更新路径";
  if (complete && config.point_cloud_preprocess.window_enabled && !image_count)
    LOG(WARNING) << "回灌夹具未含图像时间戳，点云采用无图像时的回退切帧";
  if (local)
    std::cout << "local ba=" << local->nominal_state_.ba().transpose()
              << " bg=" << local->nominal_state_.bg().transpose() << '\n';
  if (result)
    std::cout << "world ba=" << init.state().nominal_state_.ba().transpose()
              << " bg=" << init.state().nominal_state_.bg().transpose()
              << '\n';
  if (result && argc == 4) {
    std::ofstream output(argv[3]);
    output << std::setprecision(17);
    output << "timestamp_ns,px,py,pz,vx,vy,vz,qx,qy,qz,qw\n";
    for (const auto& enu_state : init.states()) {
      const auto& state = enu_state.nominal_state_;
      const auto q = state.q();
      output << enu_state.timestamp_;
      for (double value :
           {state.p().x(), state.p().y(), state.p().z(), state.v().x(),
            state.v().y(), state.v().z(), q.x(), q.y(), q.z(), q.w()})
        output << ',' << value;
      output << '\n';
    }
    if (!output) return 3;
  }
  if (sdk_state)
    std::cout << "SDK world position="
              << sdk_state->nominal_state_.p().transpose()
              << " visualization=" << config.visualization.enabled
              << " recording=" << config.recording.enabled << '\n';
  return result || sdk_state ? 0 : 1;
}
