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
#include "modules/map/plane_refinement.hpp"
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
  CHECK(stats && stats->samples.Count() == 160);
  CHECK(stats->samples.Variance().head<3>().isZero());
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
bool OptimizeSubmaps(SubmapManager& manager, const MappingConfig& config) {
  std::optional<SubmapGraphResult> result;
  LoopClosure backend(config, [&](SubmapGraphResult update) {
    result = std::move(update);
  });
  backend.Request(manager.GraphSnapshot(1));
  backend.Flush();
  return result && manager.ApplyGraph(*result);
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
  CHECK(OptimizeSubmaps(manager, config));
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
  CHECK(OptimizeSubmaps(manager, config.mapping));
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
void CheckLoopClosure(bool overlapping) {
  LocalizationConfig config;
  config.recording.enabled = config.recording.refine_map_on_exit = true;
  config.mapping.loop_closure_enabled = true;
  config.mapping.submap_keyframes = 2;
  config.mapping.local_keyframes = 3;
  config.mapping.relative_position_std_m = .6;
  MapWorker map(config);
  auto frame = [&](double time, bool revisit = false) {
    auto value = std::make_shared<LidarFrame>();
    value->timestamp = Time(time);
    const auto append = [&](double x, double y, double z) {
      if (revisit && !overlapping) x += 30.;
      value->points.push_back({{x, y, z}, Eigen::Matrix3d::Identity(), 1.});
    };
    for (int i = 0; i <= 27; ++i) {
      for (int j = 0; j <= 19; ++j)
        append(.4 * i, .4 * j, 0.);
      for (int k = 1; k <= 10; ++k) {
        append(.4 * i, 0., .4 * k);
        if (i <= 19) append(0., .4 * i, .4 * k);
      }
    }
    return value;
  };
  auto pose = Eigen::Isometry3d::Identity();
  pose.translation().y() = -1.5;
  const auto generation = map.Begin(true, {{frame(0), pose}});
  map.ObserveGnss(generation, {Time(0), {0, 0, 0}, Eigen::Vector3d::Constant(.3)});
  CHECK(map.Submit(generation, {frame(1), pose, false, true}));
  map.Flush();
  const auto initial = map.TakeChanges(generation);
  CHECK(initial.size() == 1);
  const auto old_points = initial.front().points;
  const auto old_poses = initial.front().keyframes;
  const auto add = [&](double time, double x, bool revisit = false) {
    auto at = Eigen::Isometry3d::Identity();
    at.translation().x() = x;
    map.ObserveGnss(generation, {Time(time), {x, 0, 0}, Eigen::Vector3d::Constant(.3)});
    CHECK(map.Submit(generation, {frame(time, revisit), at, false, true}));
  };
  add(15, 24);
  add(16, 24);
  add(30, 40);
  add(31, 40);
  add(50, 0, true);
  add(51, 0, true);
  add(52, .4, true);  // 封存重访子图，仍在前端活动窗口内。
  map.Flush();
  const auto updates = map.TakeChanges(generation);
  const auto history = std::find_if(updates.begin(), updates.end(),
      [](const SubmapUpdate& update) { return update.id == 1; });
  if (overlapping) {
    CHECK(history != updates.end() && history->points == old_points &&
          history->keyframes == old_poses);
    CHECK(std::abs(history->enu_from_submap.translation().y()) < 1.0);
  } else {
    CHECK(history == updates.end());
  }
  const auto view = map.View(generation);
  CHECK(view && view->last_keyframe_pose.translation().isApprox(Eigen::Vector3d(.4, 0, 0)));
  const auto revisit = std::find_if(view->submaps.begin(), view->submaps.end(),
      [](const LocalMapView::Submap& submap) { return submap.id == 4; });
  CHECK(revisit != view->submaps.end() && revisit->enu_from_submap.translation().isZero());
  auto final = map.FinalGraph(generation);
  CHECK(final && final->edges.size() == (overlapping ? 1 : 0));
  CHECK(final->keyframe_clouds.count(Time(0)) == 1);
  CHECK(final->keyframe_clouds.count(Time(52)) == 1);
  if (overlapping) {
    const auto online = final->nodes[3].anchor;
    // 给在线阶段固定的子图加入独立的 ENU 约束，验证最终求解会更新它。
    final->nodes[3].fixes.push_back({Eigen::Vector3d::Zero(),
        online.translation() + Eigen::Vector3d(0, .8, 0),
        Eigen::Vector3d::Constant(.05)});
    CHECK(LoopClosure::Refine(*final, config.mapping));
    CHECK((final->nodes[3].anchor.translation() - online.translation()).norm() > .01);
  }
  std::cout << (overlapping ? "GNSS-assisted loop corrects only archived submaps PASS"
                            : "nearby GNSS with non-overlapping clouds rejects loop PASS")
            << '\n';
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
  update.keyframes = std::make_shared<const std::vector<DisplayPose>>(
      std::vector<DisplayPose>{{Time(0), Eigen::Vector3d::Zero(),
                                Eigen::Quaterniond::Identity()}});
  CHECK(recorder.LogSubmap(update));
  CHECK(recorder.LogStates({{state.timestamp_, state}}, state.timestamp_,
                           Time(100)));
  update.enu_from_submap.translation().x() = 30;
  CHECK(recorder.LogSubmap(update));
  GnssDiagnostics diagnostic;
  diagnostic.timestamp = Time(0);
  diagnostic.predicted_antenna_enu = {1, 2, 3};
  CHECK(recorder.LogGnssDiagnostics(diagnostic));
  SubmapGraph graph;
  graph.nodes.push_back({update.enu_from_submap, Eigen::Isometry3d::Identity(),
                         {{Eigen::Vector3d::Zero(), {31, 0, 0},
                           Eigen::Vector3d::Constant(.1)}},
                         {}, update.points, update.timestamp, update.keyframes});
  graph.keyframe_clouds.emplace(update.timestamp, update.points);
  CHECK(recorder.FinalizeMap(std::move(graph), {}));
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
  std::ifstream trajectory(session / "trajectory_optimized.tum");
  std::string trajectory_header;
  std::getline(trajectory, trajectory_header);
  double seconds, x;
  CHECK((trajectory >> seconds >> x) && seconds == 1. && x == 30.);
  CHECK(fs::file_size(session / "submap_graph.yaml") > 50);
  CHECK(fs::is_regular_file(session / "keyframes/1000000000.pcd"));
  PointCloud::PclCloud refined;
  CHECK(pcl::io::loadPCDFile((session / "global_map_refined.pcd").string(), refined) == 0);
  CHECK(refined.size() == 2 && refined[0].x > 30.8);
  CHECK(ResultRecorder::RefineRecordedMap(session.string()));
  CHECK(pcl::io::loadPCDFile((session / "global_map.pcd").string(), world) == 0);
  CHECK(world[0].x < 30.1);
  std::ifstream input(session / "gnss_diagnostics.csv");
  std::string header, row;
  std::getline(input, header);
  std::getline(input, row);
  CHECK(header.find("lever_error_x") != std::string::npos && !row.empty());
  std::cout << "corrected full PCD, local submap PCD + anchors, GNSS "
               "diagnostics CSV PASS\n";
}

void CheckAdjacentRegistration() {
  auto target = std::make_shared<PointCloud::PclCloud>();
  for (int i = 0; i < 24; ++i)
    for (int j = 1; j <= 16; ++j) {
      target->emplace_back(.4f * i, .4f * j, 0.f, 1.f);
      target->emplace_back(.4f * i, 0.f, .4f * j, 1.f);
      target->emplace_back(0.f, .4f * i, .4f * j, 1.f);
    }
  const Eigen::Isometry3d correct = Eigen::Translation3d(2., .5, 0.) *
      Eigen::AngleAxisd(.05, Eigen::Vector3d::UnitZ());
  auto odometry = correct;
  odometry.translation() += Eigen::Vector3d(.45, -.3, .22);
  odometry.rotate(Eigen::AngleAxisd(.03, Eigen::Vector3d::UnitZ()));
  auto source = std::make_shared<PointCloud::PclCloud>();
  for (const auto& point : *target) {
    const Eigen::Vector3d local = correct.inverse() * point.getVector3fMap().cast<double>();
    source->emplace_back(local.x(), local.y(), local.z(), 1.f);
  }
  auto distant = std::make_shared<PointCloud::PclCloud>(*target);
  auto next = Eigen::Isometry3d::Identity();
  next.translation().x() = 100.;
  SubmapGraph graph;
  graph.nodes.push_back({Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
                         {}, {}, target});
  graph.nodes.push_back({odometry, odometry, {}, {}, source});
  graph.nodes.push_back({odometry * next, next, {}, {}, distant});
  CHECK(LoopClosure::Refine(graph, {}));
  const auto matched = graph.nodes[0].anchor.inverse() * graph.nodes[1].anchor;
  CHECK(matched.isApprox(correct, .015));
  CHECK(graph.nodes[1].from_previous.isApprox(odometry));
  const auto fallback = graph.nodes[1].anchor.inverse() * graph.nodes[2].anchor;
  CHECK(fallback.isApprox(next, 1e-5));
  std::cout << "adjacent GICP replaces biased odometry, no overlap keeps odometry PASS\n";
}

void CheckPlaneRefinement() {
  auto cloud = std::make_shared<PointCloud::PclCloud>();
  for (int i = 1; i <= 108; ++i)
    for (int j = 1; j <= 72; ++j) {
      const float a = 0.23f * i + 0.1f, b = 0.24f * j + 0.1f;
      cloud->emplace_back(a, b, .45f, 1.f);
      if (j < 30) {
        cloud->emplace_back(a, 3.25f, b, 1.f);
        cloud->emplace_back(5.3f, a, b, 1.f);
      }
    }
  const auto origin = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d biased = Eigen::Translation3d(0., .32, .35) *
      Eigen::AngleAxisd(.014, Eigen::Vector3d::UnitX());
  auto distant = origin;
  distant.translation().x() = 100.;
  SubmapGraph graph;
  graph.nodes.push_back({origin, origin, {}, {}, cloud});
  graph.nodes.push_back({distant, distant, {}, {}, cloud});
  graph.nodes.push_back({biased, distant.inverse() * biased, {}, {}, cloud});
  graph.edges.push_back({0, 2, origin, Eigen::Matrix4d::Identity()});

  auto no_overlap = graph;
  no_overlap.nodes[2].anchor = distant;
  CHECK(!RefineMapPlanes(no_overlap, .2));
  CHECK(no_overlap.nodes[2].anchor.isApprox(distant));
  CHECK(RefineMapPlanes(graph, .2));
  const auto refined = graph.nodes[0].anchor.inverse() * graph.nodes[2].anchor;
  CHECK(refined.translation().norm() < .55 * biased.translation().norm());

  // 子图锚点正确时，仍能纠正子图内单帧造成的错层并重新投点。
  graph.nodes[0].anchor = graph.nodes[2].anchor = origin;
  graph.nodes[0].keyframes = std::make_shared<const std::vector<DisplayPose>>(
      std::vector<DisplayPose>{{1, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()}});
  graph.nodes[2].keyframes = std::make_shared<const std::vector<DisplayPose>>(
      std::vector<DisplayPose>{{3, biased.translation(), Eigen::Quaterniond(biased.linear())}});
  graph.keyframe_clouds = {{1, cloud}, {3, cloud}};
  CHECK(RefineMapPlanes(graph, .2));
  const auto& a = graph.nodes[0].keyframes->front();
  const auto& b = graph.nodes[2].keyframes->front();
  CHECK((a.position - b.position).norm() < .55 * biased.translation().norm());
  CHECK(graph.nodes[2].points != cloud && !graph.nodes[2].points->empty());
  std::cout << "held-out planes correct loop and keyframe offsets, no overlap keeps poses PASS\n";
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
    CheckLoopClosure(true);
    CheckLoopClosure(false);
    CheckAdjacentRegistration();
    CheckPlaneRefinement();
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
