#pragma once

#include <deque>

#include "modules/imu/imu_history.hpp"
#include "modules/initialization/static_initializer.hpp"
#include "modules/map/map_worker.hpp"

namespace SLAM::Localization {
// 用静止 IMU 先验和运动 GNSS 构造同刻 ENU 节点初值。
class MotionInitializer {
 public:
  explicit MotionInitializer(const LocalizationConfig& config,
                             const ImuHistory& imus,
                             MapWorker* map);
  bool Start(StaticInitializationSeed seed, uint64_t onset);
  bool AddImu(const Imu& imu);
  void AddObservation(Observation observation);
  std::optional<InitializationWindow> PrepareWindow(bool align_inputs = true);
  std::optional<SensorState> State() const;
  std::optional<SensorState> StateAt(uint64_t time) const;
  bool CommitOptimization(
      InitializationResult& result,
      const std::vector<std::shared_ptr<const PointCloud>>& pending_lidar) const;
  bool active() const { return latest_imu_.has_value(); }
  void Reset();

 private:
  void AddFrame(SensorState state, std::optional<LidarFrame> cloud = {},
                std::optional<InitializationGnssObservation> gnss = {});
  void UseGnss(const Observation& observation);
  void UseLidarFrame(const LidarFrame& frame);
  void AdvanceStaticPrior(const Imu& previous, const Imu& imu);
  std::optional<InitializationWindow::StaticImuPrior> StaticPriorAt(
      uint64_t time) const;
  std::optional<HeadingSeed> MotionSeed(const Gnss& gnss,
                                        const InitializationGnssObservation& position,
                                        const SensorState& state) const;
  struct GnssSeed {
    uint64_t timestamp;
    Eigen::Vector3d antenna_position;
    std::optional<Eigen::Vector3d> antenna_velocity;
  };

  const LocalizationConfig& config_;
  const ImuHistory& imus_;
  const Eigen::Vector3d lever_arm_;
  const uint64_t node_interval_ns_;
  const uint64_t window_duration_ns_;
  SensorState static_state_;
  std::optional<Imu> latest_imu_;
  std::deque<GnssSeed> gnss_seeds_;
  std::multimap<uint64_t, Observation> replay_observations_;
  InitializationWindow window_;
  std::optional<Gnss> origin_anchor_;
  std::map<GnssStatus, Eigen::Vector3d> gnss_static_std_;
  std::deque<InitializationWindow::StaticImuPrior> static_priors_;
  uint64_t motion_begin_ = 0, static_end_ = 0, last_frame_ = 0,
           attempted_at_ = 0, last_gnss_node_ = 0;
  uint64_t first_good_ = 0, last_good_ = 0, heading_begin_ = 0;
  size_t good_fixes_ = 0;
  double heading_delta_ = 0;
  MapWorker* map_;
};
}  // namespace SLAM::Localization
