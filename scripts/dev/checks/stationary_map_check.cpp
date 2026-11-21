#include <glog/logging.h>
#include <pcl/io/pcd_io.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

#include "modules/lidar/lidar_processor.hpp"
#include "modules/map/display_map.hpp"
#include "modules/map/map_worker.hpp"
#include "modules/map/voxel_map.hpp"
#include "modules/imu/stationary_detector.hpp"
#include "modules/system/recording/result_recorder.hpp"

using namespace SLAM::Localization;
namespace fs = std::filesystem;
#undef CHECK
#define CHECK(x)                                                     \
  do {                                                               \
    if (!(x))                                                        \
      throw std::runtime_error(std::string(#x) +                     \
                               " line=" + std::to_string(__LINE__)); \
  } while (0)
namespace {
uint64_t Time(double t) {
  return 1'000'000'000 + uint64_t(std::llround(t * 1e9));
}
SensorState State(double t) {
  SensorState state;
  state.timestamp_ = state.imu_.meas_ts_ns = Time(t);
  state.imu_.acc = {0, 0, kStandardGravity};
  return state;
}
void CheckStationary() {
  auto& detector = StationaryDetector::GetInstance();
  CHECK(detector.Init({}, kStandardGravity));
  auto stationary = [&](double time) {
    return detector.StateAt(Time(time)) == MotionState::kStationary;
  };
  for (int i = 0; i <= 120; ++i) detector.AddImu(State(i * .01).imu_);
  CHECK(!detector.Ready() && !detector.Statistics());
  CHECK(detector.StateAt(Time(1.2)) == MotionState::kUnknown);
  for (int i = 121; i <= 160; ++i) detector.AddImu(State(i * .01).imu_);
  CHECK(detector.Ready());
  const auto stats = detector.Statistics();
  CHECK(stats && stats->samples.count == 160);
  CHECK(stats->samples.AccelVariance().isZero());
  CHECK(stationary(1.6));
  CHECK(stationary(1.595));
  CHECK(!stationary(1.605));
  CHECK(!stationary(-.01));

  auto moving = State(1.61).imu_;
  moving.gyr = {0, 0, 2};
  detector.AddImu(moving);
  CHECK(stationary(1.6));
  CHECK(!stationary(1.605));
  CHECK(!stationary(1.61));

  detector.AddImu(State(2).imu_);
  CHECK(!detector.Ready());
  CHECK(!stationary(1.5));
  CHECK(!stationary(2.));
  moving.meas_ts_ns = Time(2.05);
  detector.AddImu(moving);
  for (std::size_t i = 1; i < StationaryDetector::kWindowSamples; ++i)
    detector.AddImu(State(2.05 + i * .05).imu_);
  CHECK(!stationary(2.05 + (StationaryDetector::kWindowSamples - 1) * .05));
  const double next = 2.05 + StationaryDetector::kWindowSamples * .05;
  detector.AddImu(State(next).imu_);
  CHECK(stationary(next));
  detector.Stop();
  std::cout << "IMU stationary history, transitions and gaps PASS\n";
}
void CheckCapacity() {
  VoxelMapOptions config;
  config.max_points_per_voxel = 10;
  config.max_points_per_leaf = 2;
  config.split_threshold = 4;
  VoxelMap map(config);
  PointCloud::PclCloud repeated;
  for (int i = 0; i < 100; ++i)
    repeated.push_back(pcl::PointXYZI(.1, .1, .1, 1));
  CHECK(map.Insert(repeated) == 2);
  PointCloud::PclCloud varied;
  for (int x = 0; x < 4; ++x)
    for (int y = 0; y < 4; ++y)
      varied.push_back(pcl::PointXYZI(.1 + .2 * x, .1 + .2 * y, .7, 1));
  map.Insert(varied);
  CHECK(map.Size() == 10);
  CHECK(map.NearestK({.5, .5, .5}, 100, 2).size() == 10);
  CHECK(map.Crop({0, 0, 0}, {.15, .15, .15}));
  CHECK(map.Size() == 2);
  CHECK(map.Insert(varied) == 8);
  CHECK(map.Size() == 10);
  std::cout << "voxel/leaf capacity, duplicate saturation, crop capacity "
               "recovery and KNN PASS\n";
}
PointCloud::PclCloud Points(double x = 0) {
  PointCloud::PclCloud p;
  p.push_back(pcl::PointXYZI(x, 0, 0, 1));
  p.push_back(pcl::PointXYZI(x + 1, 0, 0, 1));
  return p;
}
void CheckSubmaps() {
  MappingConfig config;
  config.submap_keyframes = 2;
  SubmapManager manager(config);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  CHECK(manager.ShouldInsert(Time(0), pose, false));
  manager.Insert(Time(0), Points(), pose);
  pose.translation().x() = 1;
  CHECK(!manager.ShouldInsert(Time(1), pose, true));
  CHECK(manager.ShouldInsert(Time(1), pose, false));
  manager.Insert(Time(1), Points(-1), pose);
  pose.translation().x() = 2;
  manager.Insert(Time(2), Points(-2), pose);
  CHECK(manager.Size() == 2 && manager.Keyframes() == 3);
  DisplayMap display(.1);
  for (auto& update : manager.TakeChanges()) display.SetSubmap(update);
  CHECK(display.Snapshot().size() == 2);
  display.CommitBefore(Time(100));
  Eigen::Isometry3d correction = Eigen::Isometry3d::Identity();
  correction.translation().y() = 1;
  manager.ApplyNavigationCorrection(correction);
  pose = correction * pose;
  CHECK(!manager.ShouldInsert(Time(3), pose,
                              false));  // 公共 ENU 修正不会伪造运动关键帧。
  CHECK(manager.Optimize(Time(5)));
  for (auto& update : manager.TakeChanges()) display.SetSubmap(update);
  for (const auto& point : display.Snapshot())
    CHECK(std::abs(point.y - 1) < 1e-4);
  CHECK(std::abs(manager.KeyframePose(Time(0))->translation().y() - 1) < 1e-4);
  CHECK(!display.TakeChanges().empty());
  CHECK(display.TakeChanges().empty());
  DisplayMap old(.1);
  auto cloud = std::make_shared<const PointCloud::PclCloud>(Points());
  SubmapUpdate update{1, Time(0), Eigen::Isometry3d::Identity(), cloud};
  old.SetSubmap(update);
  old.TakeChanges();
  old.CommitBefore(Time(100));
  update.enu_from_submap.translation().x() = 30;
  old.SetSubmap(update);
  bool removed = false;
  for (auto& [key, chunk] : old.TakeChanges())
    removed = removed || chunk->empty();
  CHECK(removed);
  for (const auto& point : old.Snapshot()) CHECK(point.x >= 30);
  std::cout << "keyframe admission, rigid submaps, historical anchor "
               "optimization and old chunk removal PASS\n";
}
void CheckActiveMapAgreement() {
  LocalizationConfig config;
  config.mapping.submap_keyframes = 3;
  SubmapManager manager(config.mapping);
  LidarProcessor local(config);
  DisplayMap global(.01);
  std::vector<Eigen::Isometry3d> expected;
  for (int i = 0; i < 9; ++i) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() =
        Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    pose.translation() = Eigen::Vector3d(i * 2., i * .3, 0);
    expected.push_back(pose);
    const auto cloud = Points();
    manager.Insert(Time(i), cloud, pose);
    if (i >= 3) {
      NominalState state;
      state.set_p(pose.translation());
      state.set_q(Eigen::Quaterniond(pose.linear()));
      LidarFrame frame;
      for (const auto& point : cloud)
        frame.points.push_back({Eigen::Vector3d(point.x, point.y, point.z),
                                Eigen::Matrix3d::Identity(), point.intensity});
      local.Insert(frame, state);
    }
  }
  manager.SetLocalWindowStart(Time(3));  // 局部窗口同时覆盖两个子图。
  auto correction = Eigen::Isometry3d::Identity();
  correction.linear() =
      Eigen::AngleAxisd(.002, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  correction.translation() = Eigen::Vector3d(.003, -.002, .001);
  for (int i = 0; i < 50; ++i) {
    manager.ApplyNavigationCorrection(correction);
    local.ApplyWorldCorrection(correction);
    for (int j = 3; j < 9; ++j) expected[j] = correction * expected[j];
  }
  // GNSS 拉动已退出局部窗口的历史子图，不能单独旋转仍参与匹配的子图。
  manager.AddGnss(Time(0), expected[0].translation(),
                  expected[0].translation() + Eigen::Vector3d(0, 1, 0),
                  Eigen::Vector3d::Constant(.1));
  manager.Optimize(Time(20));
  for (int i = 3; i < 9; ++i)
    CHECK(manager.KeyframePose(Time(i))->matrix().isApprox(expected[i].matrix(),
                                                           1e-10));
  for (auto& update : manager.TakeChanges()) global.SetSubmap(update);
  VoxelMap reference;
  reference.Insert(global.Snapshot());
  for (const auto& point : local.MapSnapshot()) {
    auto near = reference.NearestK({point.x, point.y, point.z}, 1, .001);
    CHECK(!near.empty());
  }
  const auto frozen = *manager.KeyframePose(Time(3));
  manager.SetLocalWindowStart(Time(6));
  manager.ApplyNavigationCorrection(correction);
  CHECK(
      manager.KeyframePose(Time(3))->matrix().isApprox(frozen.matrix(), 1e-12));
  CHECK(manager.KeyframePose(Time(6))->matrix().isApprox(
      (correction * expected[6]).matrix(), 1e-10));
  std::cout << "multi-submap local/global yaw agreement, archived optimization "
               "and window advance PASS\n";
}
void CheckAsyncMap() {
  LocalizationConfig config;
  config.mapping.submap_keyframes = 2;
  config.mapping.local_keyframes = 4;
  MapWorker map(config);
  auto frame = [](double t) {
    auto value = std::make_shared<LidarFrame>();
    value->timestamp = Time(t);
    for (const auto& p : Points())
      value->points.push_back({{p.x, p.y, p.z}, Eigen::Matrix3d::Identity(), 0});
    return value;
  };
  const Eigen::Isometry3d origin = Eigen::Isometry3d::Identity();
  const auto generation = map.Begin(true, {{frame(0), origin}});
  map.Flush();
  const auto first = map.View(generation);
  CHECK(first && first->last_keyframe == Time(0));
  Eigen::Isometry3d pose = origin;
  pose.translation().x() = 2;
  CHECK(map.Submit(generation, {frame(1), pose}));
  map.Flush();
  const auto sealed = map.View(generation);
  CHECK(sealed->last_keyframe == Time(1));
  pose.translation().x() = 4;
  CHECK(map.Submit(generation, {frame(2), pose}));
  map.Flush();
  const auto two = map.View(generation);
  CHECK(two->submaps.size() == 2);
  CHECK(two->submaps.front().index == sealed->submaps.front().index);
  CHECK(first->last_keyframe == Time(0));
  CHECK(first->NearestK({4, 0, 0}, 1, .1).empty());
  CHECK(!two->NearestK({4, 0, 0}, 1, .1).empty());
  Eigen::Isometry3d correction = origin;
  correction.translation().y() = 3;
  map.Correct(generation, correction);
  map.Flush();
  const auto shifted = map.View(generation);
  CHECK(shifted->submaps.front().index == two->submaps.front().index);
  CHECK(!shifted->NearestK({4, 3, 0}, 1, .1).empty());
  CHECK(!two->NearestK({4, 0, 0}, 1, .1).empty());
  CHECK(map.TakeChanges(generation).size() == 2);
  const auto next = map.Begin(false, {{frame(3), origin}});
  CHECK(!map.Submit(generation, {frame(4), pose}));
  map.Flush();
  CHECK(!map.View(generation));
  CHECK(map.View(next)->last_keyframe == Time(3));
  CHECK(map.TakeChanges(next).empty());
  std::cout << "asynchronous map views, submap index reuse and session isolation PASS\n";
}
void CheckRecording(const fs::path& root) {
  RecordingConfig config;
  config.enabled = true;
  config.directory = root.string();
  ResultRecorder recorder(config);
  const auto directory = fs::path(recorder.directory());
  auto state = State(0);
  CHECK(recorder.BeginSession(state));
  SubmapUpdate update{1, Time(0), Eigen::Isometry3d::Identity(),
                      std::make_shared<const PointCloud::PclCloud>(Points())};
  CHECK(recorder.LogSubmap(update));
  CHECK(recorder.LogStates({{state.timestamp_, state}}, state.timestamp_,
                           Time(100)));
  update.enu_from_submap.translation().x() = 30;
  CHECK(recorder.LogSubmap(update));
  GnssDiagnostics diagnostic;
  diagnostic.timestamp = Time(0);
  diagnostic.predicted_antenna_enu = {1, 2, 3};
  CHECK(recorder.LogGnssDiagnostics(diagnostic));
  CHECK(recorder.Stop());
  fs::path session;
  for (const auto& entry : fs::directory_iterator(directory))
    if (entry.is_directory()) session = entry.path();
  CHECK(!session.empty());
  PointCloud::PclCloud world, local;
  CHECK(pcl::io::loadPCDFile((session / "global_map.pcd").string(), world) ==
        0);
  CHECK(pcl::io::loadPCDFile((session / "submaps/1.pcd").string(), local) == 0);
  CHECK(world.size() == 2 && local.size() == 2);
  CHECK(world[0].x >= 30 && local[0].x == 0);
  CHECK(fs::file_size(session / "submaps.csv") > 50);
  std::ifstream input(session / "gnss_diagnostics.csv");
  std::string header, row;
  std::getline(input, header);
  std::getline(input, row);
  CHECK(header.find("lever_error_x") != std::string::npos && !row.empty());
  std::cout << "corrected full PCD, local submap PCD + anchors, GNSS "
               "diagnostics CSV PASS\n";
}
}  // namespace
int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  try {
    CheckStationary();
    CheckCapacity();
    CheckSubmaps();
    CheckActiveMapAgreement();
    CheckAsyncMap();
    const auto stamp =
        std::chrono::steady_clock::now().time_since_epoch().count();
    CheckRecording(argc > 1 ? fs::path(argv[1])
                            : fs::path("/tmp/msfslam-stationary-check-" +
                                       std::to_string(stamp)));
  } catch (const std::exception& e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
  }
}
