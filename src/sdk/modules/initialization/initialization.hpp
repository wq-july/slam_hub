#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <optional>
#include <vector>

#include "common/thread_base.hpp"
#include "common/time_buffer.hpp"
#include "modules/filter/filter.hpp"
#include "modules/gnss/gnss_processor.hpp"
#include "modules/initialization/optimization.hpp"
#include "modules/lidar/lidar_worker.hpp"

namespace SLAM::Localization {

enum class InitializationStage {
  kStaticInitializing,
  kDynamicInitializing,
  kInitialized,
  kFailed
};

// 初始化线程独占前端滤波器，初值回放完成后再交还。
class Initialization : private ThreadBase {
 public:
  explicit Initialization(const LocalizationConfig& config);
  ~Initialization() override;

  void SetInputs(const TimeBuffer<Imu, std::deque>& imus, GnssProcessor& gnss,
                 TimeBuffer<Observation, std::multimap>& observations);
  void SetFilter(Filter& filter) { filter_ = &filter; }
  void SetLidarWorker(LidarWorker& lidar) { lidar_ = &lidar; }
  void SetMapWorker(MapWorker& map) { map_ = &map; }
  bool Init();

  // 单次非阻塞推进。工作线程和同步回灌共用。
  void Process();
  bool TakeResult(uint64_t& observation_start, uint64_t& map_generation,
                  std::vector<SensorState>* states = nullptr);
  std::optional<SensorState> BootstrapState() const;
  InitializationStage stage() const { return stage_.load(); }
  bool IsInitialized() const {
    return stage() == InitializationStage::kInitialized;
  }

 private:
  void Run();
  bool StaticInitialize();
  void DynamicInitialize();
  void InitializeWithGraphOptimization(uint64_t latest_imu_time);
  void InitializeWithFilterOnly(uint64_t latest_imu_time);
  bool UpdateEnuHeading(const Observation& position);
  bool SeedEnuHeading(SensorState state, const Observation& observation,
                      const Eigen::Vector3d& direction);
  bool InitializeHeading();
  const Observation* ReliableVelocity(uint64_t begin, uint64_t end) const;
  bool PredictThrough(uint64_t timestamp);
  bool UpdateFilter(const Observation& observation,
                    std::vector<MapKeyframe>* keyframes = nullptr);
  void RetainObservations();
  void Commit(std::vector<SensorState> states, std::vector<MapKeyframe> keyframes,
              const std::vector<Imu>& graph_imus);
  bool ReplayAndCommit(const std::vector<SensorState>& states,
                       std::vector<MapKeyframe> keyframes,
                       const std::vector<Imu>& graph_imus);

  LocalizationConfig config_;
  const TimeBuffer<Imu, std::deque>* imus_ = nullptr;
  GnssProcessor* gnss_ = nullptr;
  LidarWorker* lidar_ = nullptr;
  MapWorker* map_ = nullptr;
  Filter* filter_ = nullptr;
  TimeBuffer<Observation, std::multimap>* observations_ = nullptr;
  Optimization optimizer_;
  LidarProcessor matching_;

  mutable std::mutex mutex_;
  std::condition_variable stop_;
  std::optional<SensorState> bootstrap_state_;
  std::atomic<InitializationStage> stage_{
      InitializationStage::kStaticInitializing};

  const uint64_t window_duration_ns_;
  SensorState static_state_;
  NoiseCovariance process_noise_ = NoiseCovariance::Zero();
  std::optional<LidarFrame> static_reference_;
  double lidar_position_std_ = 0, lidar_rotation_std_ = 0;
  std::multimap<uint64_t, Observation> window_observations_;
  std::optional<Observation> heading_start_;
  uint64_t previous_heading_fix_ = 0, confirmed_heading_time_ = 0;
  bool enu_heading_seeded_ = false;
  uint64_t last_gnss_ = 0, last_lidar_ = 0, attempted_end_ = 0;
  uint64_t last_accepted_gnss_ = 0;
  std::optional<Eigen::Vector3d> last_map_position_;
  bool retaining_observations_ = false;

  uint64_t observation_start_ = 0, map_generation_ = 0;
  std::vector<SensorState> optimized_states_;
  bool result_taken_ = false;
};

}  // namespace SLAM::Localization
