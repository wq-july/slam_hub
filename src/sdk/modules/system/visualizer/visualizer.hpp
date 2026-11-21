#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include "common/config/config.hpp"
#include "common/reference.hpp"
#include "common/sensor/image.hpp"
#include "common/sensor/point_cloud.hpp"
#include "common/state.hpp"
#include "modules/map/display_map.hpp"

namespace SLAM::Localization {
class ReferenceProjector;
struct VisualizationStatus {
  bool requested = false, running = false, failed = false;
  uint64_t batches = 0, flush_timeouts = 0, dropped = 0;
};

// Shared asynchronous output. Media use separate latest-frame slots so that
// large frames cannot evict pose tasks. Encoding/network work stays off inputs.
class Visualizer {
 public:
  explicit Visualizer(const VisualizerConfig& config = {},
                      std::shared_ptr<ReferenceProjector> projection = {});
  ~Visualizer();
  Visualizer(const Visualizer&) = delete;
  Visualizer& operator=(const Visualizer&) = delete;

  bool enabled() const;
  VisualizationStatus status() const;
  std::uint64_t dropped() const;
  // Drain the bounded queue and join; false indicates an output failure.
  bool Stop();

  // 最终初始化后开始 ENU 会话；INS 使用同一地理原点，不拟合显示变换。
  // 独立控制槽不会被高频位姿或媒体任务挤掉；新会话清除旧地图。
  bool BeginSession(const SensorState& enu_initial_state);
  // 直接使用 ENU 天线位置。
  bool LogGnss(uint64_t timestamp, const Eigen::Vector3d& enu_position,
               std::optional<Eigen::Vector3d> predicted_antenna = {});

  // Copy only sampled position/orientation, including corrected replay history.
  bool LogStates(const std::map<uint64_t, SensorState>& states,
                 uint64_t from_time = 0);
  bool LogReference(const ReferenceState& reference);
  bool LogImage(std::shared_ptr<const Image> image);
  bool LogPointCloud(std::shared_ptr<const PointCloud> point_cloud,
                     const Eigen::Isometry3d& lidar_to_imu);
  // 局部地图存储坐标快照及其 ENU 变换；空快照清空局部地图。
  bool LogMap(
      std::shared_ptr<const PointCloud::PclCloud> map,
      const Eigen::Isometry3d& enu_from_map = Eigen::Isometry3d::Identity());
  // 子图几何与锚点分别更新；纯位姿修正不重发整张点云。
  bool LogSubmaps(std::vector<SubmapUpdate> submaps);
  bool ClearMaps();
  // 全局地图仅提交发生变化的空间块；同一块积压时合并为最新版本。
  bool LogGlobalMap(DisplayMapChunks chunks);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace SLAM::Localization
