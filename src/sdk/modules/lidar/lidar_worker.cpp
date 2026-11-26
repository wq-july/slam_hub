#include "modules/lidar/lidar_worker.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include "modules/imu/stationary_detector.hpp"

namespace SLAM::Localization {

LidarWorker::LidarWorker(const LocalizationConfig& config,
                        TimeBuffer<Observation, std::multimap>& observations)
    : processor_(config),
      stationary_speed_limit_(config.stationary.max_fused_speed_mps),
      observations_(observations),
      calibration_(config),
      thread_(&LidarWorker::Run, this) {}

LidarWorker::~LidarWorker() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  changed_.notify_one();
  thread_.join();
}

bool LidarWorker::SetPointCloud(std::shared_ptr<const PointCloud> cloud) {
  if (!cloud) return false;
  if (!StationaryDetector::GetInstance().Ready()) return true;
  std::lock_guard<std::mutex> lock(mutex_);
  inputs_.push_back(std::move(cloud));
  if (input_eviction_enabled_ && inputs_.size() > 64) inputs_.pop_front();
  return true;
}

bool LidarWorker::CanDispatch() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return !dispatch_paused_ && !working_ && !job_ && !inputs_.empty();
}

bool LidarWorker::Advance(
    const TimeBuffer<Imu, std::deque>& imus, std::optional<uint64_t> prediction_ready,
    const std::function<std::optional<SensorState>(uint64_t)>& state_at,
    std::shared_ptr<const LocalMapView> map, uint64_t min_time) {
  const auto ready = imus.LatestTime();
  if (!ready) return false;
  const bool collect_graph = !map && initializing_.load();
  const auto& detector = StationaryDetector::GetInstance();
  const auto motion_begin = collect_graph ? detector.FirstMotionTime()
                                         : std::nullopt;
  std::shared_ptr<const PointCloud> cloud;
  bool stationary = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (dispatch_paused_ || working_ || job_) return false;
    while (!inputs_.empty()) {
      const auto time = inputs_.front()->meas_ts_ns;
      if (time > *ready) return false;
      const auto state = detector.StateAt(time);
      if (time <= min_time || state == MotionState::kUnknown) {
        inputs_.pop_front();
        continue;
      }
      stationary = state == MotionState::kStationary &&
                   (!motion_begin || time < *motion_begin);
      if (map && (!prediction_ready || time > *prediction_ready)) return false;
      if (!map && !collect_graph && !stationary) return false;
      cloud = std::move(inputs_.front());
      inputs_.pop_front();
      break;
    }
  }
  if (!cloud) return false;
  Job job;
  const auto state = map ? state_at(cloud->meas_ts_ns) : std::nullopt;
  // 匀速行驶时 IMU 可能平稳，正常建图用同刻融合速度排除误判。
  if (stationary && state &&
      state->nominal_state_.v().norm() > stationary_speed_limit_)
    stationary = false;
  job.stationary = stationary;
  if (!stationary && map) {
    if (!state) return false;
    job.prediction = *state;
    job.imus = imus.Around(cloud->meas_ts_ns, 256);
    job.map = std::move(map);
  }
  job.cloud = std::move(cloud);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (dispatch_paused_) {
      inputs_.push_front(std::move(job.cloud));
      return false;
    }
    job_ = std::move(job);
  }
  changed_.notify_one();
  return true;
}

bool LidarWorker::AdvanceInitialization(
    const TimeBuffer<Imu, std::deque>& imus) {
  return Advance(imus, std::nullopt, {}, nullptr, 0);
}

StaticLidarSnapshot LidarWorker::StaticStatistics() const {
  std::lock_guard<std::mutex> lock(calibration_mutex_);
  return calibration_.Snapshot();
}

void LidarWorker::SetInputEvictionEnabled(bool enabled) {
  std::lock_guard<std::mutex> lock(mutex_);
  input_eviction_enabled_ = enabled;
}

void LidarWorker::PauseDispatch(bool pause) {
  std::lock_guard<std::mutex> lock(mutex_);
  dispatch_paused_ = pause;
}

std::vector<std::shared_ptr<const PointCloud>> LidarWorker::PendingClouds(
    uint64_t after, uint64_t through) const {
  std::vector<std::shared_ptr<const PointCloud>> pending;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& cloud : inputs_)
    if (cloud->meas_ts_ns > after && cloud->meas_ts_ns <= through)
      pending.push_back(cloud);
  return pending;
}

void LidarWorker::DiscardThrough(uint64_t through) {
  std::lock_guard<std::mutex> lock(mutex_);
  while (!inputs_.empty() && inputs_.front()->meas_ts_ns <= through)
    inputs_.pop_front();
}

void LidarWorker::FinishInitialization() {
  initializing_.store(false);
  PauseDispatch(false);
}

void LidarWorker::Reset() {
  Flush();
  initializing_.store(true);
  has_static_reference_.store(false);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    inputs_.clear();
    dispatch_paused_ = false;
  }
  std::lock_guard<std::mutex> lock(calibration_mutex_);
  calibration_.Reset();
  stationary_segment_ = false;
  last_gravity_time_ = 0;
}

void LidarWorker::Flush() {
  std::unique_lock<std::mutex> lock(mutex_);
  idle_.wait(lock, [this] { return !working_ && !job_; });
}

void LidarWorker::PublishGravity(
    uint64_t timestamp, const StructuralGravityMeasurement& measurement) {
  // 同一立面的连续扫描高度相关，限制结构观测为至多 2 Hz。
  if (last_gravity_time_ &&
      (timestamp <= last_gravity_time_ || timestamp - last_gravity_time_ < 500'000'000))
    return;
  auto gravity = StructuralGravity::MakeObservation(timestamp, measurement);
  observations_.Push(timestamp, std::move(gravity));
  last_gravity_time_ = timestamp;
}

void LidarWorker::PublishObservation(LidarFrame frame, const Job& job) {
  const auto time = frame.timestamp;
  if (frame.structural_gravity) {
    PublishGravity(time, *frame.structural_gravity);
  }
  const bool had_map = job.map && !job.map->Empty();
  Observation observation;
  if (had_map && job.map->last_keyframe < time) {
    std::pair<double, double> registration_std;
    {
      std::lock_guard<std::mutex> lock(calibration_mutex_);
      registration_std = calibration_.RegistrationStd();
    }
    observation = processor_.MakeObservation(
        frame, job.prediction.nominal_state_, job.map.get(),
        registration_std.first, registration_std.second);
  }
  observation.timestamp_ = time;
  observation.type_ = ObservationType::kLidar;
  LidarObservationData data;
  data.frame = std::make_shared<const LidarFrame>(std::move(frame));
  data.had_map = had_map;
  if (job.map) {
    data.generation = job.map->generation;
    data.navigation = job.map->navigation;
  }
  observation.lidar_ = std::make_shared<const LidarObservationData>(std::move(data));
  observations_.Push(time, std::move(observation));
}

void LidarWorker::Run() {
  for (;;) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      changed_.wait(lock, [this] { return stopping_ || job_; });
      if (stopping_) return;
      working_ = true;
      job = std::move(*job_);
      job_.reset();
    }
    const auto start = std::chrono::steady_clock::now();
    try {
      if (job.stationary) {
        std::lock_guard<std::mutex> lock(calibration_mutex_);
        if (!stationary_segment_) calibration_.Reset();
        stationary_segment_ = true;
        const auto timestamp = job.cloud->meas_ts_ns;
        calibration_.Add(std::move(job.cloud));
        if (calibration_.HasReference()) has_static_reference_.store(true);
        if (!initializing_.load()) {
          const auto snapshot = calibration_.Snapshot();
          if (snapshot.structural_gravity && snapshot.gravity_timestamp == timestamp) {
            PublishGravity(timestamp, *snapshot.structural_gravity);
          }
        }
      } else {
        {
          std::lock_guard<std::mutex> lock(calibration_mutex_);
          stationary_segment_ = false;
        }
        if (job.map) {
          if (auto frame = processor_.Prepare(
                  std::move(job.cloud), job.imus, job.prediction)) {
            const auto time = frame->timestamp;
            PublishObservation(std::move(*frame), job);
            const double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            LOG_EVERY_T(INFO, 5) << "激光处理: scan_ns=" << time
                                << " processing_ms=" << ms
                                << " map_keyframe_ns=" << job.map->last_keyframe;
          }
        } else if (job.cloud->has_point_time && job.cloud->IsValid()) {
          // 初始化图在节点状态确定后统一去畸变和配准。
          const auto& offsets = job.cloud->point_time_offsets_s;
          const auto bounds = std::minmax_element(offsets.begin(), offsets.end());
          const auto time = job.cloud->meas_ts_ns;
          const long double scan_begin = time + *bounds.first * 1e9L;
          if (scan_begin >= 0 && *bounds.second <= 0) {
            LidarFrame frame;
            frame.timestamp = time;
            frame.scan_begin = std::llround(scan_begin);
            frame.raw = std::move(job.cloud);
            PublishObservation(std::move(frame), job);
          }
        }
      }
    } catch (const std::exception& error) {
      LOG(ERROR) << "激光任务失败: " << error.what();
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      working_ = false;
    }
    idle_.notify_all();
  }
}

}  // namespace SLAM::Localization
