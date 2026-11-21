#pragma once

#include <atomic>
#include <condition_variable>
#include <optional>

#include "common/thread_base.hpp"
#include "common/timestamp_queue.hpp"
#include "modules/gnss/gnss_processor.hpp"
#include "modules/imu/imu_history.hpp"
#include "modules/initialization/motion_initializer.hpp"
#include "modules/lidar/lidar_worker.hpp"

namespace SLAM::Localization {

enum class InitializationStage {
  kCollectingStatic,
  kWaitingForMotion,
  kCollectingMotion,
  kInitialized
};

// 同一初始化线程准备 GNSS/IMU 初值、求解图优化并回放后续观测。
class Initializer : private ThreadBase {
 public:
  Initializer(const LocalizationConfig& config, const ImuHistory& imus,
              GnssProcessor& gnss, LidarWorker* lidar,
              TimestampQueue<Observation>& observations, MapWorker* map,
              TimestampQueue<Observation>& graph_observations);
  ~Initializer() override;

  bool Init();
  std::optional<InitializationResult> Process();
  std::optional<InitializationResult> TakeResult();
  std::optional<SensorState> BootstrapState() const;
  InitializationStage stage() const { return stage_.load(); }
  bool IsInitialized() const { return stage() == InitializationStage::kInitialized; }

 private:
  void Run();
  std::optional<InitializationResult> Step();
  // 两个阶段均由 Step 持锁推进。
  bool AdvanceStaticInitialization(uint64_t imu_ready,
                                   const StationaryDetector& detector);
  bool AdvanceMotionInitialization();
  std::optional<InitializationResult> SolveGraph(InitializationWindow window);
  std::optional<InitializationResult> InitializeFromGnss(uint64_t ready);
  std::optional<SensorState> Initialize(const Observation& observation,
                                        const std::deque<Imu>& imus);
  struct Sample {
    Eigen::Vector3d position_std, velocity_std;
    double yaw_variance = 0;
  };
  bool Qualify(const Gnss& gnss, Sample& sample, const char*& reason) const;
  void ClearQuality();

  LocalizationConfig config_;
  const ImuHistory& imus_;
  GnssProcessor& gnss_;
  LidarWorker* lidar_;
  TimestampQueue<Observation>& observations_;
  TimestampQueue<Observation>& graph_observations_;
  mutable std::mutex mutex_;
  std::condition_variable stop_;
  MotionInitializer motion_initializer_;
  InitializationOptimizer optimizer_;
  LidarProcessor matching_;
  std::optional<ImuStaticStatistics> static_imu_;
  std::optional<SensorState> static_seed_;
  std::optional<InitializationResult> result_;
  std::multimap<uint64_t, Observation> graph_inputs_;
  bool retaining_observations_ = false;
  std::atomic<InitializationStage> stage_{InitializationStage::kCollectingStatic};
  std::optional<uint64_t> last_input_time_, first_good_time_;
  uint64_t last_good_time_ = 0;
  size_t good_samples_ = 0;
};

}  // namespace SLAM::Localization
