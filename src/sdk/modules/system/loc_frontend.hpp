#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>

#include "common/config/config.hpp"
#include "common/fusion_diagnostics.hpp"
#include "common/observation.hpp"
#include "common/sensor/can.hpp"
#include "common/sensor/gnss.hpp"
#include "common/sensor/imu.hpp"
#include "common/state.hpp"
#include "common/thread_base.hpp"
#include "common/timestamp_queue.hpp"
#include "modules/filter/filter.hpp"
#include "modules/gnss/gnss_processor.hpp"
#include "modules/imu/imu_history.hpp"
#include "modules/imu/stationary_detector.hpp"
#include "modules/lidar/lidar_worker.hpp"
#include "modules/map/map_worker.hpp"
#include "modules/wheel/wheel_processor.hpp"

namespace SLAM {
namespace Localization {

class Visualizer;
class Initializer;
class ResultRecorder;

class LocFrontEnd : ThreadBase {
 public:
  explicit LocFrontEnd(
      std::shared_ptr<TimestampQueue<Observation>> observations = nullptr,
      std::shared_ptr<Visualizer> visualizer = nullptr,
      std::shared_ptr<ResultRecorder> recorder = nullptr);
  // 删除掉拷贝构造函数
  LocFrontEnd(const LocFrontEnd&) = delete;
  // 删除掉赋值构造函数, 确保整个系统只有一个前端
  LocFrontEnd& operator=(const LocFrontEnd&) = delete;
  ~LocFrontEnd() override;

  bool Init(const LocalizationConfig& config);

  bool SetImu(const Imu& imu);
  bool SetCan(const Can& can);
  std::optional<GnssDiagnostics> gnss_diagnostics() const;

  // 仅返回联合初始化通过后的 ENU 状态；未收敛初值使用 BootstrapState()。
  std::optional<SensorState> state() const;
  std::optional<SensorState> BootstrapState() const;
  std::optional<SensorState> StateAt(uint64_t timestamp) const;

  bool SetGnss(const Gnss& gnss);
  bool SetPointCloud(std::shared_ptr<const PointCloud> cloud);
  bool NeedsFullStaticReference() const {
    return lidar_ && lidar_->NeedsFullStaticReference();
  }
  bool WorldAligned() const;

 private:
  void Run();

  bool FrontendProcess();
  bool ProcessImus();
  bool ProcessObservations(bool finishing = false);
  void ProcessPendingWheel(uint64_t ready);
  bool ProcessInitialization();
  void AdvanceLidar();
  bool ApplyLidarObservation(Observation observation, bool finishing);
  void ProcessStationary();
  void ApplyNavigationCorrection(const NominalState& before,
                                 std::optional<MapGnssFix> fix = {});
  void ResetEstimation();
  void PublishStates(bool force = false);
  void ReportUpdate(ObservationType type, uint64_t timestamp,
                    ObservationUpdateResult result, const NominalState& before,
                    const Observation* observation = nullptr);
  bool CanApplyStationaryConstraints(const SensorState& state) const;

 private:
  std::shared_ptr<Visualizer> visualizer_;
  std::shared_ptr<ResultRecorder> recorder_;
  std::unique_ptr<GnssProcessor> gnss_processor_;
  Filter filter_;
  std::unique_ptr<MapWorker> map_worker_;
  std::unique_ptr<LidarWorker> lidar_;
  uint64_t map_generation_ = 0;
  bool waiting_for_first_map_ = false;
  std::unique_ptr<WheelProcessor> wheel_processor_;
  StationaryDetector& stationary_detector_ = StationaryDetector::GetInstance();
  bool owns_stationary_detector_ = false;
  std::unique_ptr<Initializer> initializer_;
  bool stationary_ = false;
  uint64_t zupt_time_ = 0, last_submap_output_ = 0;
  std::optional<GnssDiagnostics> gnss_diagnostics_;
  Eigen::Vector3d lever_error_sum_ = Eigen::Vector3d::Zero();
  double lever_error_squared_ = 0;
  uint64_t lever_error_samples_ = 0;
  uint64_t displayed_map_revision_ = 0;
  std::map<uint64_t, SubmapUpdate> display_submap_updates_;
  std::optional<uint64_t> displayed_map_time_;
  std::shared_ptr<TimestampQueue<Observation>> observation_queue_;
  TimestampQueue<Observation> graph_observation_queue_{20'000};

  LocalizationConfig config_;
  // 各路输入独立维护时间顺序。
  std::mutex imu_input_mutex_, gnss_input_mutex_, wheel_input_mutex_,
      cloud_input_mutex_;
  ImuHistory imu_history_;
  std::deque<Can> wheel_inputs_;
  std::optional<uint64_t> last_received_imu_ts_, last_received_gnss_ts_;
  std::optional<uint64_t> last_received_wheel_ts_, last_received_cloud_ts_;
  // 保护前端滤波、初始化结果交接和对外状态快照。
  mutable std::mutex processing_mutex_;

  uint64_t gnss_initialization_time_ = 0;
  uint64_t gnss_accepted_ = 0, gnss_rejected_ = 0, lidar_accepted_ = 0;
  uint64_t lidar_rejected_ = 0, lidar_no_matches_ = 0;
  uint64_t wheel_accepted_ = 0, wheel_rejected_ = 0;
  uint64_t zupt_accepted_ = 0;
  uint64_t update_report_time_ = 0;
  double max_position_update_m_ = 0, max_yaw_update_deg_ = 0;
  double last_gnss_nis_ = 0;
  double last_wheel_nis_ = 0;
  Eigen::Vector3d last_gnss_residual_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d last_gnss_sigma_ = Eigen::Vector3d::Zero();
};

}  // namespace Localization
}  // namespace SLAM
