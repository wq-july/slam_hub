#include <algorithm>
#include <chrono>
#include <iostream>
#include <thread>

#include "common/pose_sample.hpp"
#include "common/transform/coordinate.hpp"
#include "modules/map/voxel_map.hpp"
#include "modules/system/visualizer/visualizer.hpp"
using namespace SLAM::Localization;
namespace {
void Require(bool value) {
  if (!value) throw std::runtime_error("Display map check failed");
}
PointCloud::PclCloud Point(float x, float y = 0, float z = 0) {
  PointCloud::PclCloud cloud;
  cloud.push_back(pcl::PointXYZI(x, y, z, 1));
  return cloud;
}
void CheckGlobalMap() {
  DisplayMap global(.3);
  auto cloud = Point(9.95f);
  cloud.push_back(pcl::PointXYZI(10.05f, 0, 0, 1));
  global.SetFrame(10, cloud);
  Require(global.Snapshot().size() ==
          1);  // 同一体素跨空间块边界仍只保留一个点。
  global.SetFrame(20, Point(100));
  global.TakeChanges();
  Require(!global.HasChanges());
  global.CommitBefore(15);
  global.SetFrame(20, Point(200));  // 历史回放替换贡献，不留下 x=100 的残影。
  auto changed = global.TakeChanges();
  Require(changed.at({10, 0, 0})->empty());
  Require(changed.at({19, 0, 0})->size() == 1);
  Require(global.Snapshot().size() == 2);
  global.SetFrame(30, Point(9.96f));
  global.CommitBefore(40);
  Require(global.Snapshot().size() == 2);  // 长期地图不会因重复扫描增长。
  global.SetFrame(20, Point(300));
  Require(global.Snapshot().size() == 2);  // 已固化帧不被过期更新重新打开。
  VoxelMap local;
  local.Insert(global.Snapshot());
  local.Crop({190, -10, -10}, {210, 10, 10});
  Require(local.Size() == 1 && global.Snapshot().size() == 2);
  global.Clear();
  Require(global.Snapshot().empty());
  for (const auto& [key, points] : global.TakeChanges())
    Require(points->empty());
  std::cout
      << "global retention, sparse voxels, replay replacement, clear PASS\n";
}
DisplayPose LocalPose(int i, double x, double y = 0) {
  return {1'000'000'000ULL + uint64_t(i) * 100'000'000ULL,
          {x, y, 0},
          Eigen::Quaterniond::Identity()};
}
Eigen::Vector3d SquarePosition(double distance) {
  if (distance <= 25) return {distance, 0, 0};
  if (distance <= 50) return {25, distance - 25, 0};
  if (distance <= 75) return {75 - distance, 25, 0};
  if (distance <= 100) return {0, 100 - distance, 0};
  return {distance - 100, 0, 0};
}
DisplayPose InsPose(const DisplayPose& pose) { return pose; }
void CheckAlignmentRecording(const std::string& path) {
  VisualizerConfig config;
  config.enabled = true;
  config.recording_path = path;
  config.queue_capacity = 1024;
  config.queue_bytes = 1024 * 1024;
  config.trajectory_points = 500;
  Visualizer vis(config);
  SensorState initial;
  initial.timestamp_ = LocalPose(0, 0).timestamp;
  Require(vis.BeginSession(initial));
  Require(
      vis.LogMap(std::make_shared<const PointCloud::PclCloud>(Point(4, 5, 6))));
  DisplayMap global(config.map_voxel_size_m);
  global.SetFrame(initial.timestamp_, Point(4, 5, 6));
  Require(vis.LogGlobalMap(global.TakeChanges()));
  Require(
      vis.LogGnss(initial.timestamp_, {4, 5, 6}, Eigen::Vector3d(4.1, 5, 6)));
  // 先送估计、再延迟送同步 INS。参考直接使用同一 ENU，不等待累计路程。
  for (int i = 0; i <= 105; ++i) {
    SensorState state;
    auto pose = LocalPose(i, i);
    pose.position = SquarePosition(i);
    state.timestamp_ = pose.timestamp;
    state.nominal_state_.set_p(pose.position);
    Require(vis.LogStates({{state.timestamp_, state}}));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  for (int i = 0; i <= 111; ++i) {
    auto local = LocalPose(i, i - .5);
    local.position = SquarePosition(i - .5);
    local.timestamp -= 50'000'000;  // 与估计错开 50 ms，必须插值后配对。
    const auto ins = InsPose(local);
    ReferenceState ref;
    ref.timestamp = ins.timestamp;
    ref.geodetic = false;
    ref.position = ins.position;
    ref.orientation = ins.orientation;
    Require(vis.LogReference(ref));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  // 后续 INS 异常不重新拟合变换；局部离开后全局旧块仍保留。
  ReferenceState ref;
  ref.timestamp = LocalPose(120, 0).timestamp;
  ref.geodetic = false;
  ref.position = {1000, 2000, 3000};
  Require(vis.LogReference(ref));
  Require(vis.LogMap(
      std::make_shared<const PointCloud::PclCloud>(Point(24, 5, 6))));
  Require(vis.Stop());
  std::cout
      << "shared ENU, no trajectory fitting, unchanged GNSS/maps recording: "
      << path << '\n';
}

void CheckCompleteTrajectory(const std::string& path) {
  VisualizerConfig config;
  config.enabled = true;
  config.recording_path = path;
  config.queue_capacity = 1;
  config.queue_bytes = 1024;
  config.trajectory_points = 2;  // 仅限制 GNSS 散点，不得截断完整轨迹。
  Visualizer vis(config);
  auto pose = [](int i) {
    return DisplayPose{1'000'000'000ULL + uint64_t(i) * 50'000'000ULL,
                       {i * .1, std::sin(i * .01), 0},
                       Eigen::Quaterniond::Identity()};
  };
  // INS 提前覆盖全部会话，t0 超出同步环形缓存后仍须保留和找到锚点。
  for (int i = 0; i <= 3500; ++i) {
    const auto ins = InsPose(pose(i));
    ReferenceState r;
    r.timestamp = ins.timestamp;
    r.position = ins.position;
    r.orientation = ins.orientation;
    Require(vis.LogReference(r));
  }
  SensorState initial;
  initial.timestamp_ = pose(400).timestamp;
  initial.nominal_state_.set_p(pose(400).position);
  Require(vis.BeginSession(initial));
  for (int i = 400; i <= 3500; ++i) {
    SensorState state;
    state.timestamp_ = pose(i).timestamp;
    state.nominal_state_.set_p(pose(i).position);
    Require(vis.LogStates({{state.timestamp_, state}}));
  }
  Require(vis.Stop());
  Require(vis.dropped() == 0);
  std::cout << "complete 3501-point INS history, pre-init anchor, coalesced "
               "pose updates, static trajectory chunks: "
            << path << '\n';
}

}  // namespace
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  CheckGlobalMap();
  VoxelMap map;
  PointCloud::PclCloud cloud;
  cloud.push_back(pcl::PointXYZI(-.1f, 0, 0, 1));
  cloud.push_back(pcl::PointXYZI(1, 0, 0, 2));
  cloud.push_back(pcl::PointXYZI(15, 0, 0, 3));
  auto revision = map.revision();
  map.Insert(cloud);
  if (map.revision() == revision || map.Snapshot().size() != 3) return 1;
  revision = map.revision();
  map.Crop({-100, -100, -100}, {100, 100, 100});
  if (map.revision() != revision) return 1;
  VisualizerConfig config;
  config.enabled = true;
  config.recording_path = argv[1];
  Visualizer visualizer(config);
  auto send = [&] {
    if (!visualizer.LogMap(std::make_shared<const PointCloud::PclCloud>(cloud)))
      throw std::runtime_error("Map rejected");
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  };
  send();
  std::reverse(cloud.begin(), cloud.end());
  send();  // 同一地图重排，不应重绘。
  cloud[2].x = -.2f;
  send();  // 仅修改负坐标空间块。
  cloud.erase(cloud.begin());
  send();  // 删除 x=15 的空间块。
  cloud.clear();
  send();  // 清空后不能留下旧图。
  cloud.push_back(pcl::PointXYZI(1, 0, 0, 2));
  send();  // 已删除的空间块能够再次显示。
  if (!visualizer.Stop()) return 1;
  std::cout << "map revision/snapshot and static recording produced: "
            << argv[1] << '\n';
  CheckAlignmentRecording(std::string(argv[1]) + ".aligned.rrd");
  CheckCompleteTrajectory(std::string(argv[1]) + ".complete.rrd");
}
