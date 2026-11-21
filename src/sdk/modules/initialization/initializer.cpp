#include "modules/initialization/initializer.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <system_error>
#include <utility>

#include "modules/initialization/initialization_aligner.hpp"

namespace SLAM::Localization {
Initializer::Initializer(const LocalizationConfig& config, const ImuHistory& imus,
                         GnssProcessor& gnss, LidarWorker* lidar,
                         TimestampQueue<Observation>& observations,
                         MapWorker* map,
                         TimestampQueue<Observation>& graph_observations)
    : config_(config),
      imus_(imus),
      gnss_(gnss),
      lidar_(lidar),
      observations_(observations),
      graph_observations_(graph_observations),
      motion_initializer_(config_, imus, map),
      optimizer_(config_),
      matching_(config_) {
  if (!config_.gnss_initialization.IsValid() ||
      !config_.gnss_to_imu.translation().allFinite() ||
      !config_.WheelCalibrationIsValid())
    throw std::invalid_argument("Invalid initialization configuration");
}

Initializer::~Initializer() {
  RequestFinish();
  stop_.notify_one();
  if (thread_ && thread_->joinable()) thread_->join();
  if (retaining_observations_) {
    observations_.SetEvictionEnabled(true);
    lidar_->SetInputEvictionEnabled(true);
  }
}

bool Initializer::Init() {
  if (thread_) return false;
  try {
    thread_ = std::make_unique<std::thread>(&Initializer::Run, this);
  } catch (const std::system_error& error) {
    LOG(ERROR) << "无法启动初始化线程: " << error.what();
    return false;
  }
  return true;
}

void Initializer::Run() {
  while (!CheckFinishRequest()) {
    if (auto result = Step()) {
      std::lock_guard<std::mutex> lock(mutex_);
      result_ = std::move(result);
      break;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    stop_.wait_for(lock, std::chrono::milliseconds(5),
                   [this] { return CheckFinishRequest(); });
  }
  SetFinish();
}

std::optional<InitializationResult> Initializer::Process() {
  return thread_ ? std::nullopt : Step();
}

std::optional<InitializationResult> Initializer::TakeResult() {
  std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(result_, std::nullopt);
}

std::optional<SensorState> Initializer::BootstrapState() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (result_) return result_->state;
  if (auto state = motion_initializer_.State()) return state;
  return static_seed_;
}

std::optional<InitializationResult> Initializer::Step() {
  if (IsInitialized()) return {};
  auto& detector = StationaryDetector::GetInstance();
  const auto ready = imus_.Latest();
  if (!ready || !detector.Ready()) return {};
  if (!lidar_) return InitializeFromGnss(*ready);
  std::optional<InitializationWindow> window;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!motion_initializer_.active() &&
        !AdvanceStaticInitialization(*ready, detector))
      return {};
    if (!AdvanceMotionInitialization()) return {};
    const auto end = motion_initializer_.State()->timestamp_;
    const auto duration_ns = uint64_t(config_.lio.window_duration_s * 1e9);
    const auto begin = end - std::min(end, duration_ns);
    while (graph_observations_.PopIf([begin](uint64_t time) {
      return time < begin;
    })) {}
    window = motion_initializer_.PrepareWindow(false);
  }
  if (!window) return {};

  // 求解及交接期间继续收集观测和待去畸变的原始扫描，直到前端接管。
  if (!retaining_observations_) {
    observations_.SetEvictionEnabled(false);
    lidar_->SetInputEvictionEnabled(false);
    retaining_observations_ = true;
  }
  auto optimized = SolveGraph(std::move(*window));
  if (!optimized || CheckFinishRequest()) return {};

  lidar_->PauseDispatch(true);
  lidar_->Flush();
  const auto start = std::chrono::steady_clock::now();
  uint64_t replay_end;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!AdvanceMotionInitialization()) {
      lidar_->PauseDispatch(false);
      return {};
    }
    replay_end = motion_initializer_.State()->timestamp_;
  }
  const auto pending_lidar =
      lidar_->PendingClouds(optimized->state.timestamp_, replay_end);
  if (!motion_initializer_.CommitOptimization(*optimized, pending_lidar)) {
    lidar_->PauseDispatch(false);
    return {};
  }
  if (!pending_lidar.empty())
    lidar_->DiscardThrough(pending_lidar.back()->meas_ts_ns);
  stage_ = InitializationStage::kInitialized;
  LOG(INFO) << "初始化交接耗时: merge_ms="
            << std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - start).count();
  return optimized;
}

bool Initializer::AdvanceStaticInitialization(
    uint64_t imu_ready, const StationaryDetector& detector) {
  auto stats = detector.LastStationaryStatistics();
  const auto gnss = gnss_.StaticStatistics();
  const auto moving = gnss_.MotionSince();
  if (stats && moving && *moving <= stats->last.meas_ts_ns) {
    const auto before_motion = imus_.Around(*moving, 1);
    if (before_motion.size() == 2 &&
        stats->begin <= before_motion.front().meas_ts_ns) {
      const auto tail = imus_.Between(*moving, stats->last.meas_ts_ns);
      for (const auto& imu : tail)
        if (imu.meas_ts_ns >= *moving && imu.meas_ts_ns <= stats->last.meas_ts_ns)
          stats->samples.Remove(imu);
      stats->last = before_motion.front();
    } else {
      stats.reset();
    }
  }
  if (stats &&
      (!static_imu_ || static_imu_->last.meas_ts_ns != stats->last.meas_ts_ns)) {
    if (auto seed = MakeStaticSeed(config_, *stats, gnss,
            lidar_ ? lidar_->StaticStatistics() : StaticLidarSnapshot{})) {
      static_imu_ = *stats;
      static_seed_ = seed->state;
    }
  }
  if (!static_imu_) return false;

  stage_ = InitializationStage::kWaitingForMotion;
  const bool gnss_detected_motion = moving && *moving > static_imu_->begin;
  if (detector.StateAt(imu_ready) != MotionState::kMoving &&
      !gnss_detected_motion)
    return false;

  auto seed = MakeStaticSeed(
      config_, *static_imu_, gnss,
      lidar_ ? lidar_->StaticStatistics() : StaticLidarSnapshot{});
  const uint64_t motion_start = gnss_detected_motion ? *moving : imu_ready;
  if (!seed || !motion_initializer_.Start(std::move(*seed), motion_start))
    return false;

  stage_ = InitializationStage::kCollectingMotion;
  return true;
}

bool Initializer::AdvanceMotionInitialization() {
  const auto previous_time = motion_initializer_.State()->timestamp_;
  for (const auto& imu : imus_.After(previous_time)) {
    if (!motion_initializer_.AddImu(imu)) {
      motion_initializer_.Reset();
      static_imu_.reset();
      static_seed_.reset();
      stage_ = InitializationStage::kCollectingStatic;
      return false;
    }
  }
  const auto imu_ready = motion_initializer_.State()->timestamp_;
  while (auto observation = observations_.PopIf(
             [imu_ready](uint64_t t) { return t <= imu_ready; })) {
    motion_initializer_.AddObservation(std::move(*observation));
    if (!motion_initializer_.active()) {
      stage_ = InitializationStage::kCollectingStatic;
      return false;
    }
  }
  return true;
}

std::optional<InitializationResult> Initializer::SolveGraph(
    InitializationWindow window) {
  const auto first = window.frames.front().state.timestamp_;
  const auto last = window.frames.back().state.timestamp_;
  while (auto observation = graph_observations_.Pop()) {
    const auto time = observation->timestamp_;
    if (time >= first) graph_inputs_.emplace(time, std::move(*observation));
  }
  graph_inputs_.erase(graph_inputs_.begin(), graph_inputs_.lower_bound(first));
  uint64_t imu_begin = first;
  for (auto& frame : window.frames) {
    const auto time = frame.state.timestamp_;
    const auto [begin, end] = graph_inputs_.equal_range(time);
    bool found_gnss = !frame.gnss, found_lidar = !frame.lidar;
    for (auto it = begin; it != end; ++it) {
      const auto& event = it->second;
      if (frame.lidar && event.lidar_) {
        frame.lidar = *event.lidar_->frame;
        imu_begin = std::min(imu_begin, frame.lidar->scan_begin);
        found_lidar = true;
      }
      if (frame.gnss && event.gnss_fix_) {
        frame.gnss->position = event.measurement_;
        frame.gnss->sigma = event.noise_covariance_.diagonal().cwiseSqrt();
        found_gnss = true;
      }
      if (frame.gnss && event.type_ == ObservationType::kGnssVelocity)
        frame.gnss_velocity = InitializationGnssVelocity{
            event.measurement_, event.noise_covariance_.diagonal().cwiseSqrt()};
    }
    if (!found_gnss || !found_lidar) return {};
  }
  window.imus = imus_.Between(imu_begin, last);
  const auto start = std::chrono::steady_clock::now();
  auto result = optimizer_.Solve(window, matching_);
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
  LOG(INFO) << "初始化图优化耗时: configured_s="
            << config_.lio.window_duration_s << " span_s=" << (last - first) * 1e-9
            << " nodes=" << window.frames.size() << " imus=" << window.imus.size()
            << " solve_ms=" << elapsed_ms << " success=" << bool(result);
  return result;
}

std::optional<InitializationResult> Initializer::InitializeFromGnss(uint64_t ready) {
  while (auto observation = observations_.PopIf(
             [ready](uint64_t t) { return t <= ready; })) {
    if (observation->type_ != ObservationType::kGnss || !observation->gnss_fix_)
      continue;
    const auto samples = imus_.Around(observation->timestamp_, 1);
    if (auto state = Initialize(*observation, {samples.begin(), samples.end()})) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        static_seed_ = *state;
      }
      stage_ = InitializationStage::kInitialized;
      InitializationResult result;
      result.state = *state;
      result.observation_start = observation->timestamp_;
      return result;
    }
  }
  return {};
}

namespace {
bool SelectStd(const Eigen::Vector3d& reported, const Eigen::Vector3d& fallback,
               Eigen::Vector3d& result) {
  result = fallback;
  for (int i = 0; i < 3; ++i) {
    if (std::isnan(reported[i]) || reported[i] == 0) continue;
    if (!std::isfinite(reported[i]) || reported[i] < 0 ||
        !std::isfinite(reported[i] * reported[i]))
      return false;
    result[i] = reported[i];
  }
  return true;
}
}  // namespace

bool InitializationConfig::IsValid() const {
  if (static_reference_lla && (!static_reference_lla->allFinite() ||
                               std::abs(static_reference_lla->x()) > 180 ||
                               std::abs(static_reference_lla->y()) > 90))
    return false;
  for (double value :
       {min_speed, max_angular_speed, roll_pitch_std, gyro_bias_std,
        accel_bias_std, max_heading_std, position_std.x(), position_std.y(),
        position_std.z(), velocity_std.x(), velocity_std.y(), velocity_std.z(),
        max_position_std.x(), max_position_std.y(), max_position_std.z(),
        max_velocity_std.x(), max_velocity_std.y(), max_velocity_std.z()})
    if (!std::isfinite(value) || value <= 0 || !std::isfinite(value * value) ||
        value * value <= 0)
      return false;
  return max_heading_std <= std::acos(-1.0) / 2 && min_satellites <= 256 &&
         min_good_samples > 0 && min_good_samples <= 10000 &&
         min_good_duration_ns <= 60'000'000'000ULL && max_gnss_gap_ns > 0 &&
         max_gnss_gap_ns <= 60'000'000'000ULL &&
         max_imu_time_offset_ns <= 100'000'000 &&
         heading_duration_ns <= 10'000'000'000ULL &&
         !allowed_statuses.empty() &&
         std::all_of(allowed_statuses.begin(), allowed_statuses.end(),
                     IsUsableGnssStatus);
}

bool Initializer::Qualify(const Gnss& gnss, Sample& sample,
                          const char*& reason) const {
  reason = "position/status";
  if (!gnss.HasValidPosition() ||
      std::find(config_.gnss_initialization.allowed_statuses.begin(),
                config_.gnss_initialization.allowed_statuses.end(),
                gnss.status) ==
          config_.gnss_initialization.allowed_statuses.end())
    return false;
  reason = "satellites/velocity";
  if (gnss.num_sats < config_.gnss_initialization.min_satellites ||
      !gnss.linear_velocity.allFinite())
    return false;
  reason = "position/velocity uncertainty";
  if (!SelectStd(gnss.position_std_dev,
                 config_.gnss_initialization.position_std,
                 sample.position_std) ||
      !SelectStd(gnss.linear_velocity_std_dev,
                 config_.gnss_initialization.velocity_std,
                 sample.velocity_std) ||
      (sample.position_std.array() >
       config_.gnss_initialization.max_position_std.array())
          .any() ||
      (sample.velocity_std.array() >
       config_.gnss_initialization.max_velocity_std.array())
          .any())
    return false;
  reason = "horizontal speed/heading uncertainty";
  const double speed = gnss.linear_velocity.head<2>().norm();
  if (!std::isfinite(speed) || speed < config_.gnss_initialization.min_speed)
    return false;
  const Eigen::Vector2d jacobian(-gnss.linear_velocity.y(),
                                 gnss.linear_velocity.x());
  sample.yaw_variance = (jacobian / (speed * speed))
                            .cwiseProduct(sample.velocity_std.head<2>())
                            .squaredNorm();
  if (!std::isfinite(sample.yaw_variance) ||
      sample.yaw_variance > config_.gnss_initialization.max_heading_std *
                                config_.gnss_initialization.max_heading_std)
    return false;
  return true;
}

void Initializer::ClearQuality() {
  first_good_time_.reset();
  good_samples_ = 0;
}

std::optional<SensorState> Initializer::Initialize(
    const Observation& observation, const std::deque<Imu>& imus) {
  const auto& gnss = *observation.gnss_fix_;
  if (IsInitialized() || gnss.measurement_time > uint64_t(INT64_MAX))
    return std::nullopt;
  if (last_input_time_ && gnss.measurement_time <= *last_input_time_)
    return std::nullopt;
  last_input_time_ = gnss.measurement_time;
  Sample sample;
  const char* reason = nullptr;
  if (!Qualify(gnss, sample, reason)) {
    ClearQuality();
    LOG_EVERY_T(INFO, 5.0) << "GNSS initialization waiting: " << reason
                           << ", status=" << GetGnssStatusStr(gnss.status);
    return std::nullopt;
  }
  if (first_good_time_ && gnss.measurement_time - last_good_time_ >
                              config_.gnss_initialization.max_gnss_gap_ns)
    ClearQuality();
  if (!first_good_time_) first_good_time_ = gnss.measurement_time;
  last_good_time_ = gnss.measurement_time;
  ++good_samples_;
  if (good_samples_ < config_.gnss_initialization.min_good_samples ||
      gnss.measurement_time - *first_good_time_ <
          config_.gnss_initialization.min_good_duration_ns)
    return std::nullopt;

  // Use an actual available IMU epoch when GNSS leads the cache slightly.
  // Position is aligned using GNSS velocity; no IMU is extrapolated or queued
  // GNSS retained for a later retry.
  Imu imu;
  if (imus.empty()) return std::nullopt;
  if (gnss.measurement_time > imus.back().meas_ts_ns) {
    if (gnss.measurement_time - imus.back().meas_ts_ns >
        config_.gnss_initialization.max_imu_time_offset_ns)
      return std::nullopt;
    imu = imus.back();
    if (!imu.acc.allFinite() || !imu.gyr.allFinite()) return std::nullopt;
  } else {
    auto aligned = InitializationAligner::ImuAt(imus, gnss.measurement_time);
    if (!aligned) return std::nullopt;
    imu = *aligned;
  }
  if (imu.gyr.norm() > config_.gnss_initialization.max_angular_speed) {
    ClearQuality();
    return std::nullopt;
  }
  const double time_offset =
      double(gnss.measurement_time - imu.meas_ts_ns) * 1e-9;
  if (observation.measurement_.size() != 3) return {};
  const Eigen::Vector3d position = observation.measurement_;
  const Eigen::Vector3d lever_arm = config_.gnss_to_imu.translation();
  const double yaw =
      std::atan2(gnss.linear_velocity.y(), gnss.linear_velocity.x());
  const Eigen::Quaterniond gnss_orientation(
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  const Eigen::Vector3d angle = -time_offset * imu.gyr;
  Eigen::Quaterniond orientation = gnss_orientation;
  if (angle.norm() > 0)
    orientation = gnss_orientation * Eigen::Quaterniond(Eigen::AngleAxisd(
                                         angle.norm(), angle.normalized()));
  const Eigen::Matrix3d rotation = orientation.toRotationMatrix();
  SensorState state;
  state.timestamp_ = imu.meas_ts_ns;
  state.imu_ = imu;
  state.gravity_ = config_.gravity.At(&gnss.position);
  state.nominal_state_.set_p(position - time_offset * gnss.linear_velocity -
                             rotation * lever_arm);
  state.nominal_state_.set_v(gnss.linear_velocity -
                             rotation * imu.gyr.cross(lever_arm));
  if (!state.nominal_state_.set_q(orientation)) return std::nullopt;
  state.covariance_.setZero();
  state.covariance_.diagonal().segment<3>(StateLayout::ErrorPosition) =
      (sample.position_std.array().square() +
       time_offset * time_offset * sample.velocity_std.array().square())
          .matrix();
  state.covariance_.diagonal().segment<3>(StateLayout::ErrorVelocity) =
      sample.velocity_std.array().square().matrix();
  state.covariance_.block<3, 3>(StateLayout::ErrorPosition,
                                StateLayout::ErrorVelocity) =
      (-time_offset * sample.velocity_std.array().square())
          .matrix()
          .asDiagonal();
  state.covariance_.block<3, 3>(StateLayout::ErrorVelocity,
                                StateLayout::ErrorPosition) =
      state.covariance_
          .block<3, 3>(StateLayout::ErrorPosition, StateLayout::ErrorVelocity)
          .transpose();
  state.covariance_.diagonal().segment<3>(StateLayout::ErrorRotation)
      << config_.gnss_initialization.roll_pitch_std *
             config_.gnss_initialization.roll_pitch_std,
      config_.gnss_initialization.roll_pitch_std *
          config_.gnss_initialization.roll_pitch_std,
      sample.yaw_variance;
  state.covariance_.diagonal()
      .segment<3>(StateLayout::ErrorGyroBias)
      .setConstant(config_.gnss_initialization.gyro_bias_std *
                   config_.gnss_initialization.gyro_bias_std);
  state.covariance_.diagonal()
      .segment<3>(StateLayout::ErrorAccelBias)
      .setConstant(config_.gnss_initialization.accel_bias_std *
                   config_.gnss_initialization.accel_bias_std);
  SeedWheelCalibration(config_, state);
  Predictor validation;
  if (!validation.SetState(state)) return std::nullopt;
  LOG(INFO) << "GNSS initialization completed: timestamp_ns="
            << state.timestamp_;
  return state;
}

}  // namespace SLAM::Localization
