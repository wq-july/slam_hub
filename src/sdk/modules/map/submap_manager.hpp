#pragma once
#include <array>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <vector>

#include "common/config/mapping_config.hpp"
#include "common/pose_sample.hpp"
#include "common/sensor/point_cloud.hpp"
#include "common/state.hpp"
#include "modules/loop_closure/loop_closure.hpp"

namespace SLAM::Localization {
struct SubmapUpdate {
  uint64_t id = 0, timestamp = 0;
  Eigen::Isometry3d enu_from_submap = Eigen::Isometry3d::Identity();
  std::shared_ptr<const PointCloud::PclCloud> points;
  std::shared_ptr<const std::vector<DisplayPose>> keyframes;
};
// 子图内部几何固定，ENU 锚点可调整；全局地图不随局部匹配窗口淘汰。
class SubmapManager {
 public:
  explicit SubmapManager(const MappingConfig& config = {});
  bool ShouldInsert(uint64_t time, const Eigen::Isometry3d& pose,
                    bool stationary) const;
  uint64_t Insert(uint64_t time, const PointCloud::PclCloud& imu_cloud,
                  const Eigen::Isometry3d& imu_pose);
  Eigen::Isometry3d LocalPose(const Eigen::Isometry3d& imu_pose) const;
  std::optional<Eigen::Isometry3d> KeyframePose(uint64_t time) const;
  // 局部匹配窗口内的子图与前端共用刚体修正，不参与历史锚点优化。
  void SetLocalWindowStart(uint64_t oldest_keyframe_time);
  // 启动临时地图只保留仍参与匹配的子图点云。
  void DiscardInactiveGeometry();
  void ApplyNavigationCorrection(const Eigen::Isometry3d& correction);
  void AddGnss(uint64_t time, const Eigen::Vector3d& antenna_enu,
               const Eigen::Vector3d& measurement, const Eigen::Vector3d& sigma,
               const Eigen::Isometry3d& navigation_correction =
                   Eigen::Isometry3d::Identity());
  void AddLoopFix(LoopGnssFix fix);
  SubmapGraph GraphSnapshot(uint64_t generation) const;
  bool ApplyGraph(const SubmapGraphResult& result);
  std::vector<SubmapUpdate> TakeChanges();
  void Reset();
  std::size_t Size() const { return submaps_.size(); }
  std::size_t Keyframes() const { return keyframes_.size(); }

 private:
  struct Submap {
    uint64_t time = 0;
    Eigen::Isometry3d anchor = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d from_previous = Eigen::Isometry3d::Identity();
    std::map<std::array<int64_t, 3>, PointCloud::PointType> cells;
    std::shared_ptr<const PointCloud::PclCloud> snapshot;
    std::vector<SubmapGraph::Fix> fixes;
    std::vector<LoopGnssFix> loop_fixes;
    std::shared_ptr<std::vector<DisplayPose>> keyframes =
        std::make_shared<std::vector<DisplayPose>>();
    uint64_t last_fix = 0;
  };
  struct Keyframe {
    std::size_t submap, index;
  };
  MappingConfig config_;
  std::vector<Submap> submaps_;
  std::map<uint64_t, Keyframe> keyframes_;
  std::set<std::size_t> dirty_;
  std::optional<uint64_t> local_window_start_;
  std::size_t discarded_geometry_ = 0;
  std::size_t FirstActiveSubmap() const;
  Submap* SubmapAt(uint64_t time);
};
Eigen::Isometry3d StatePose(const NominalState& state);
}  // namespace SLAM::Localization
