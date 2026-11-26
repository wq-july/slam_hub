#include <rerun/c/rerun.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "modules/system/visualizer/visualizer.hpp"

using namespace SLAM::Localization;
namespace {
std::string output;
std::atomic<bool> inject_timeout{false};
std::atomic<int> failures{0}, recovered_flushes{0}, connections{0};
std::mutex counts_mutex;
std::map<std::string, int> counts;
int Count(const std::string& path) {
  std::lock_guard<std::mutex> lock(counts_mutex);
  return counts[path];
}
void Require(bool value) {
  if (!value) throw std::runtime_error("visualizer IO regression failed");
}
template <typename Predicate>
void Wait(Predicate predicate) {
  for (int i = 0; i < 500 && !predicate(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  Require(predicate());
}
}  // namespace

// 仅测试程序替换 C API：真实编码到 RRD，确定性注入网络刷新超时。
extern "C" void __real_rr_recording_stream_flush_blocking(rr_recording_stream,
                                                          float, rr_error*);
extern "C" void __real_rr_recording_stream_log(rr_recording_stream, rr_data_row,
                                               bool, rr_error*);
extern "C" void __wrap_rr_recording_stream_connect_grpc(
    rr_recording_stream stream, rr_string, float, rr_error* error) {
  if (++connections > 1) {
    *error = {};
    return;  // 重连计数即可，保留测试的同一 RRD 文件 sink。
  }
  rr_recording_stream_save(
      stream, {output.data(), static_cast<uint32_t>(output.size())}, error);
}
extern "C" void __wrap_rr_recording_stream_flush_blocking(
    rr_recording_stream stream, float timeout, rr_error* error) {
  __real_rr_recording_stream_flush_blocking(stream, timeout, error);
  if (inject_timeout && !error->code) {
    ++failures;
    error->code = RR_ERROR_CODE_RECORDING_STREAM_FLUSH_TIMEOUT;
    std::strcpy(error->description, "injected temporary network timeout");
  } else if (failures && !error->code) {
    ++recovered_flushes;
  }
}
extern "C" void __wrap_rr_recording_stream_log(rr_recording_stream stream,
                                               rr_data_row row, bool inject,
                                               rr_error* error) {
  __real_rr_recording_stream_log(stream, row, inject, error);
  if (!error->code) {
    std::lock_guard<std::mutex> lock(counts_mutex);
    ++counts[std::string(row.entity_path.utf8,
                         row.entity_path.length_in_bytes)];
  }
}

int main(int argc, char** argv) {
  output = argc > 1 ? argv[1] : "/tmp/msfslam-visualizer-io.rrd";
  try {
    VisualizerConfig config;
    config.enabled = true;
    config.blueprint_path.clear();
    config.image_hz = config.lidar_hz = 0;
    Visualizer vis(config);
    SensorState state;
    state.timestamp_ = 1'000'000'000;
    Require(vis.BeginSession(state));
    auto cloud = std::make_shared<PointCloud::PclCloud>();
    cloud->push_back(pcl::PointXYZI(1, 1, 1, 1));
    cloud->push_back(pcl::PointXYZI(2, 2, 2, 1));
    auto keyframes = std::make_shared<std::vector<DisplayPose>>();
    keyframes->push_back({state.timestamp_, {0, 0, 0}, Eigen::Quaterniond::Identity()});
    keyframes->push_back({state.timestamp_ + 200'000'000, {1, 0, 0},
                          Eigen::Quaterniond::Identity()});
    auto pose = Eigen::Isometry3d::Identity();
    Require(vis.LogMap(cloud, pose));
    Require(vis.LogSubmaps({{7, state.timestamp_, pose, cloud, keyframes}}));
    const std::string local = "world/estimate/map/local/0_0_0";
    const std::string global = "world/estimate/map/global/submap_7/0_0_0";
    const std::string trajectory = "world/estimate/map/global/submap_7/trajectory";
    Wait([&] { return Count(local) == 1 && Count(global) == 1 && Count(trajectory) == 1; });
    for (int i = 1; i <= 10; ++i) {
      pose.linear() = Eigen::AngleAxisd(i * .01, Eigen::Vector3d::UnitZ())
                          .toRotationMatrix();
      pose.translation().x() = i * .1;
      const auto previous = Count("world/estimate/map/local");
      Require(vis.LogMap(cloud, pose));
      Require(vis.LogSubmaps({{7, state.timestamp_, pose, cloud, keyframes}}));
      Wait([&] { return Count("world/estimate/map/local") > previous; });
    }
    Require(Count(local) == 1 && Count(global) == 1 && Count(trajectory) == 1);
    inject_timeout = true;
    state.timestamp_ += 1'000'000'000;
    Require(vis.LogStates({{state.timestamp_, state}}));
    Wait([&] { return failures > 0 && vis.status().flush_timeouts > 0; });
    Require(vis.enabled());
    Require(vis.status().flush_timeouts > 0 && !vis.status().failed);
    // 断流期间输入继续到达，保留最新地图/位姿，不永久关闭输出线程。
    pose.translation().y() = 3;
    auto changed_cloud = std::make_shared<PointCloud::PclCloud>(*cloud);
    changed_cloud->push_back(pcl::PointXYZI(3, 3, 3, 1));
    auto changed_keyframes = std::make_shared<std::vector<DisplayPose>>(*keyframes);
    changed_keyframes->push_back({
        state.timestamp_, {2, 0, 0}, Eigen::Quaterniond::Identity()});
    Require(vis.LogMap(changed_cloud, pose));
    Require(vis.LogSubmaps({{7, state.timestamp_, pose, changed_cloud, changed_keyframes}}));
    for (int i = 0; i < 50; ++i) {
      state.timestamp_ += 50'000'000;
      state.nominal_state_.set_p(Eigen::Vector3d(i, 0, 0));
      Require(vis.LogStates({{state.timestamp_, state}}));
    }
    Wait([&] { return connections >= 2; });  // 长断流释放 SDK 内部积压。
    Require(vis.enabled());
    inject_timeout = false;
    Wait([&] {
      return recovered_flushes > 0 && Count(local) >= 3 && Count(global) >= 3 &&
             Count(trajectory) >= 3;
    });
    Require(vis.enabled());
    const int before_clear = Count(global);
    Require(vis.ClearMaps());
    Wait([&] { return Count(global) > before_clear; });
    const int cleared = Count(global);
    Require(vis.LogSubmaps({{7, state.timestamp_, pose, cloud}}));
    Wait([&] { return Count(global) > cleared; });
    Require(vis.Stop());
    Require(std::filesystem::file_size(output) > 0);
    std::cout << "rigid map corrections send transforms only, flush timeout "
                 "recovery, periodic sink reset, static refresh and "
                 "clear/reinsert PASS\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
