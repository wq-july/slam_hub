#include "modules/system/loc_frontend.hpp"

#include <glog/logging.h>
#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <system_error>
#include <thread>
#include <utility>

#include "modules/initialization/initialization.hpp"
#include "modules/system/recording/result_recorder.hpp"
#include "modules/system/visualizer/visualizer.hpp"

namespace SLAM::Localization {
namespace {
constexpr size_t kWheelInputCapacity = 1000;

template <typename T, typename Timestamp>
std::optional<T> PopReady(std::deque<T>& inputs, std::mutex& mutex,
                          uint64_t ready, Timestamp timestamp) {
  std::lock_guard<std::mutex> lock(mutex);
  if (inputs.empty() || std::invoke(timestamp, inputs.front()) > ready)
    return std::nullopt;
  T value = std::move(inputs.front());
  inputs.pop_front();
  return value;
}
}  // namespace

LocFrontEnd::LocFrontEnd(
    std::shared_ptr<TimeBuffer<Observation, std::multimap>> observations,
    std::shared_ptr<Visualizer> visualizer,
    std::shared_ptr<ResultRecorder> recorder)
    : visualizer_(std::move(visualizer)),
      recorder_(std::move(recorder)),
      observation_queue_(std::move(observations)) {}

LocFrontEnd::~LocFrontEnd() {
  RequestFinish();
  if (thread_ && thread_->joinable()) thread_->join();
  initializer_.reset();
  lidar_.reset();
  if (owns_stationary_detector_) stationary_detector_.Stop();
}

bool LocFrontEnd::Init(const LocalizationConfig& config) {
  if (thread_ || owns_stationary_detector_ || !config.gnss_position.IsValid())
    return false;
  if (!config.enable_lidar) {
    LOG(ERROR) << "联合初始化需要启用激光雷达输入";
    return false;
  }
  if (!config.lio.IsValid() || !config.gravity.IsValid() ||
      !config.WheelCalibrationIsValid() ||
      !config.stationary.IsValid() || !config.mapping.IsValid())
    return false;
  config_ = config;
  wheel_processor_ = std::make_unique<WheelProcessor>(config);
  if (!observation_queue_)
    observation_queue_ = std::make_shared<TimeBuffer<Observation, std::multimap>>(
        1000, Observation::UpdatePriority);
  gnss_processor_ = std::make_unique<GnssProcessor>(
      config, *observation_queue_, &imu_history_);
  map_worker_ = std::make_unique<MapWorker>(config);
  lidar_ = std::make_unique<LidarWorker>(config, *observation_queue_);
  NoiseCovariance noise = NoiseCovariance::Zero();
  const double densities[] = {config.imu_noise.gyro, config.imu_noise.accel,
                              config.imu_noise.gyro_bias,
                              config.imu_noise.accel_bias};
  for (int i = 0; i < 4; ++i) {
    const double variance = densities[i] * densities[i];
    if (!std::isfinite(densities[i]) || densities[i] < 0 ||
        !std::isfinite(variance))
      return false;
    const double floors[] = {
        config.lio.gyro_noise_floor, config.lio.accel_noise_floor,
        config.lio.gyro_walk_floor, config.lio.accel_walk_floor};
    const double density = std::max(densities[i], floors[i]);
    noise.block<3, 3>(i * 3, i * 3).diagonal().setConstant(density * density);
  }
  noise(StateLayout::WheelScaleNoise, StateLayout::WheelScaleNoise) =
      config.wheel_speed_scale_walk * config.wheel_speed_scale_walk;
  if (!filter_.SetNoiseCovariance(noise)) return false;
  owns_stationary_detector_ = stationary_detector_.Init(
      config.stationary, config.gravity.At(nullptr).norm());
  if (!owns_stationary_detector_) {
    LOG(ERROR) << "进程内静止检测器已有一条 IMU 时间轴";
    return false;
  }
  if (!StartInitialization()) {
    stationary_detector_.Stop();
    owns_stationary_detector_ = false;
    return false;
  }
  try {
    thread_ = std::make_unique<std::thread>(&LocFrontEnd::Run, this);
  } catch (const std::system_error& error) {
    LOG(ERROR) << "Failed to create frontend thread: " << error.what();
    initializer_.reset();
    stationary_detector_.Stop();
    owns_stationary_detector_ = false;
    return false;
  }
  std::thread::native_handle_type handle = thread_->native_handle();
  pthread_setname_np(handle, "LOC_Frontend");
  struct sched_param params {};
  params.sched_priority = sched_get_priority_min(SCHED_RR);
  const int error = pthread_setschedparam(handle, SCHED_RR, &params);
  if (error != 0) {
    LOG(WARNING) << "Frontend uses normal scheduling: " << std::strerror(error);
  }
  return true;
}

bool LocFrontEnd::SetImu(const Imu& imu) {
  if (!imu.acc.allFinite() || !imu.gyr.allFinite()) return false;
  std::lock_guard<std::mutex> lock(imu_input_mutex_);
  if (!gnss_processor_ ||
      (last_received_imu_ts_ && *last_received_imu_ts_ >= imu.meas_ts_ns))
    return false;
  stationary_detector_.AddImu(imu);
  imu_history_.Push(imu.meas_ts_ns, imu);
  last_received_imu_ts_ = imu.meas_ts_ns;
  return true;
}

bool LocFrontEnd::SetGnss(const Gnss& gnss) {
  const auto time = gnss.measurement_time;
  if (time > uint64_t(INT64_MAX)) return false;
  std::lock_guard<std::mutex> lock(gnss_input_mutex_);
  if (!gnss_processor_ ||
      (last_received_gnss_ts_ && time <= *last_received_gnss_ts_) ||
      !gnss_processor_->SetGnss(gnss, imu_history_.LatestTime()))
    return false;
  last_received_gnss_ts_ = time;
  return true;
}
bool LocFrontEnd::SetPointCloud(std::shared_ptr<const PointCloud> cloud) {
  if (!cloud || !lidar_) return false;
  const uint64_t time = cloud->meas_ts_ns;
  std::lock_guard<std::mutex> lock(cloud_input_mutex_);
  if ((last_received_cloud_ts_ && time <= *last_received_cloud_ts_) ||
      !lidar_->SetPointCloud(std::move(cloud)))
    return false;
  last_received_cloud_ts_ = time;
  return true;
}
bool LocFrontEnd::WorldAligned() const {
  std::lock_guard<std::mutex> lock(processing_mutex_);
  return !initializer_ && filter_.has_state();
}

bool LocFrontEnd::SetCan(const Can& can) {
  if (can.meas_ts_ns > uint64_t(INT64_MAX) ||
      (!can.has_wheel_speed && !can.has_wheel_pulses) ||
      (can.has_wheel_speed &&
       (!std::isfinite(can.velocity_rl) || !std::isfinite(can.velocity_rr))))
    return false;
  std::lock_guard<std::mutex> lock(wheel_input_mutex_);
  if (last_received_wheel_ts_ && can.meas_ts_ns <= *last_received_wheel_ts_)
    return false;
  wheel_inputs_.push_back(can);
  if (wheel_inputs_.size() > kWheelInputCapacity) wheel_inputs_.pop_front();
  last_received_wheel_ts_ = can.meas_ts_ns;
  return true;
}
std::optional<GnssDiagnostics> LocFrontEnd::gnss_diagnostics() const {
  std::lock_guard<std::mutex> lock(processing_mutex_);
  return gnss_diagnostics_;
}
void LocFrontEnd::Run() {
  while (true) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    // check finish request
    if (CheckFinishRequest()) break;
    // check pause request
    if (CheckPauseRequest()) {
      SetPause();
      while (IsPaused()) {
        if (WaitReleasePaused(std::chrono::milliseconds(10000)) ==
            WaitResult::kStopped)
          break;
      }
    }

    // frontend process core
    std::lock_guard<std::mutex> lock(processing_mutex_);
    FrontendProcess();
  }
  {
    std::lock_guard<std::mutex> lock(processing_mutex_);
    if (!initializer_ && filter_.has_state()) {
      if (lidar_) {
        lidar_->Flush();
        ProcessObservations(true);
        map_worker_->Flush();
      }
      if (!initializer_ && filter_.has_state()) {
        PublishStates(true);
        if (recorder_ && recorder_->enabled() && config_.recording.refine_map_on_exit &&
            map_worker_) {
          if (auto graph = map_worker_->FinalGraph(map_generation_))
            recorder_->FinalizeMap(std::move(*graph), config_.mapping);
        }
      }
    }
  }
  SetFinish();
}

std::optional<SensorState> LocFrontEnd::state() const {
  std::lock_guard<std::mutex> lock(processing_mutex_);
  if (initializer_ || !filter_.has_state()) return std::nullopt;
  return filter_.state();
}
std::optional<SensorState> LocFrontEnd::BootstrapState() const {
  std::lock_guard<std::mutex> lock(processing_mutex_);
  if (initializer_) return initializer_->BootstrapState();
  if (!filter_.has_state()) return std::nullopt;
  return filter_.state();
}

std::optional<SensorState> LocFrontEnd::StateAt(uint64_t timestamp) const {
  std::lock_guard<std::mutex> lock(processing_mutex_);
  if (initializer_) return std::nullopt;
  return filter_.StateAt(timestamp);
}

bool LocFrontEnd::ProcessInitialization() {
  if (!initializer_->TakeResult(gnss_initialization_time_, map_generation_))
    return false;
  gnss_processor_->FinishInitialization();
  lidar_->FinishInitialization();
  waiting_for_first_map_ = false;
  LOG(INFO) << "初始化完成，滤波状态与地图统一为 ENU: "
            << gnss_initialization_time_
            << " graph_enabled=" << config_.lio.enable_initialization_optimization;
  const auto& initial = filter_.state().nominal_state_;
  const auto rotation = initial.q().toRotationMatrix();
  LOG(INFO) << "ENU 初值：p=" << initial.p().transpose()
            << ", v=" << initial.v().transpose() << ", yaw_deg="
            << std::atan2(rotation(1, 0), rotation(0, 0)) * 180 /
                   std::acos(-1.0);
  initializer_.reset();
  if (visualizer_) visualizer_->BeginSession(filter_.state());
  if (recorder_) recorder_->BeginSession(filter_.state());
  return true;
}

bool LocFrontEnd::FrontendProcess() {
  const auto ready = imu_history_.LatestTime();
  gnss_processor_->Advance(ready);
  if (initializer_ && !ProcessInitialization()) {
    if (initializer_->stage() == InitializationStage::kFailed) {
      LOG(WARNING) << "初始化滤波时间轴不可用，重新初始化";
      ResetEstimation();
      return false;
    }
    if (ready &&
        initializer_->stage() == InitializationStage::kDynamicInitializing)
      ProcessPendingWheel(*ready);
    AdvanceLidar();
    return false;
  }
  if (!ProcessImus() || !ProcessObservations()) return false;
  AdvanceLidar();
  PublishStates();
  return true;
}

bool LocFrontEnd::ProcessImus() {
  const auto pending = imu_history_.After(filter_.state().timestamp_);
  for (const auto& imu : pending) {
    if (!filter_.Predict(imu)) {
      LOG(WARNING) << "IMU 时间缺口，重新初始化";
      ResetEstimation();
      return false;
    }
    if (!ProcessObservations()) return false;
    ProcessStationary();
    AdvanceLidar();
    if ((recorder_ && recorder_->enabled()) ||
        (visualizer_ && visualizer_->enabled()))
      PublishStates();
  }
  return true;
}
bool LocFrontEnd::CanApplyStationaryConstraints(
    const SensorState& state) const {
  // 匀速时 IMU 也可能平稳，避免把明显非零的融合速度硬拉到零。
  return config_.stationary.enabled &&
         state.nominal_state_.v().norm() <=
             config_.stationary.max_fused_speed_mps &&
         stationary_detector_.StateAt(state.timestamp_) ==
             MotionState::kStationary;
}
void LocFrontEnd::ApplyNavigationCorrection(
    const NominalState& before, std::optional<MapGnssFix> fix) {
  if (!map_worker_) return;
  const Eigen::Isometry3d correction =
      StatePose(filter_.state().nominal_state_) * StatePose(before).inverse();
  if (fix || (correction.matrix() - Eigen::Matrix4d::Identity()).norm() >= 1e-9)
    map_worker_->Correct(map_generation_, correction, std::move(fix));
}
void LocFrontEnd::ProcessStationary() {
  const bool stopped = CanApplyStationaryConstraints(filter_.state());
  if (stopped != stationary_) {
    stationary_ = stopped;
    LOG(INFO) << (stopped ? "进入静止约束" : "退出静止约束");
  }
  const auto time = filter_.state().timestamp_;
  if (!stopped ||
      (zupt_time_ && time - zupt_time_ <
                         uint64_t(config_.stationary.update_period_s * 1e9)))
    return;
  Observation zero;
  zero.type_ = ObservationType::kZeroVelocity;
  zero.timestamp_ = time;
  zero.measurement_ = Eigen::Vector3d::Zero();
  zero.noise_covariance_ = Eigen::Matrix3d::Identity() *
                           std::pow(config_.stationary.velocity_std_mps, 2);
  zero.linearize_ = [](const NominalState& state, const Eigen::VectorXd& z,
                       Eigen::VectorXd& residual, ObservationMatrix& h) {
    residual = z - state.v();
    h = ObservationMatrix::Zero(3, StateLayout::ErrorStateDim);
    h.block<3, 3>(0, StateLayout::ErrorVelocity).setIdentity();
    return true;
  };
  const auto before = filter_.state().nominal_state_;
  if (filter_.Update(std::move(zero)) == ObservationUpdateResult::kAccepted) {
    ++zupt_accepted_;
    ApplyNavigationCorrection(before);
  }
  zupt_time_ = time;
}
void LocFrontEnd::AdvanceLidar() {
  if (!lidar_ || !lidar_->CanDispatch()) return;
  if (initializer_) {
    lidar_->AdvanceInitialization(imu_history_);
    return;
  }
  auto view = map_worker_->View(map_generation_);
  if (!view) return;
  if (waiting_for_first_map_) {
    if (view->Empty()) return;
    waiting_for_first_map_ = false;
  }
  const auto min_time = std::max(gnss_initialization_time_,
                                  filter_.history().begin()->first);
  lidar_->Advance(imu_history_, filter_.state().timestamp_,
                  [&](uint64_t t) { return filter_.StateAt(t); },
                  std::move(view), min_time);
}

bool LocFrontEnd::ApplyLidarObservation(Observation observation, bool finishing) {
  const auto data = observation.lidar_;
  const auto time = observation.timestamp_;
  if (data->generation != map_generation_ || !data->frame) return true;
  if (data->had_map) {
    const auto view = map_worker_->View(map_generation_);
    if (!observation.information_model_ || !view) {
      ++lidar_no_matches_;
      LOG_EVERY_T(WARNING, 2) << "激光匹配对应不足: timestamp_ns=" << time;
      return true;
    }
    RebaseLidarObservation(observation, view->navigation * data->navigation.inverse());
    observation.lidar_.reset();
    const auto before = filter_.state().nominal_state_;
    const auto updated = filter_.Update(std::move(observation));
    ReportUpdate(ObservationType::kLidar, time, updated, before);
    if (updated == ObservationUpdateResult::kPredictionFailed) {
      if (!finishing) ResetEstimation();
      return false;
    }
    if (updated != ObservationUpdateResult::kAccepted) return true;
  } else if (waiting_for_first_map_) {
    return true;
  }

  if (const auto state = filter_.StateAt(time)) {
    const bool accepted = map_worker_->Submit(
        map_generation_, {data->frame, StatePose(state->nominal_state_),
                          CanApplyStationaryConstraints(*state)});
    if (!data->had_map) waiting_for_first_map_ = accepted;
    if (!accepted) {
      LOG_EVERY_T(WARNING, 2) << "地图队列已满，跳过本帧入图";
    }
  }
  return true;
}

void LocFrontEnd::ProcessPendingWheel(uint64_t ready) {
  while (auto wheel = PopReady(wheel_inputs_, wheel_input_mutex_, ready,
                               &Can::meas_ts_ns)) {
    if (wheel->meas_ts_ns <= gnss_initialization_time_) continue;
    if (auto observation = wheel_processor_->Process(*wheel))
      observation_queue_->Push(wheel->meas_ts_ns, std::move(*observation));
  }
}

bool LocFrontEnd::ProcessObservations(bool finishing) {
  using Result = ObservationUpdateResult;
  const uint64_t ready = filter_.state().timestamp_;
  ProcessPendingWheel(ready);
  while (finishing || (!CheckFinishRequest() && !CheckPauseRequest())) {
    auto observation =
        observation_queue_->PopIf([ready](uint64_t t) { return t <= ready; });
    if (!observation) break;
    const uint64_t observation_time = observation->timestamp_;
    if (observation_time <= gnss_initialization_time_) continue;
    if (observation->lidar_) {
      if (!ApplyLidarObservation(std::move(*observation), finishing)) return false;
      continue;
    }
    const auto type = observation->type_;
    if (type == ObservationType::kGnss && config_.mapping.loop_closure_enabled &&
        observation->gnss_fix_ &&
        gnss_processor_->IsInitializationFix(*observation->gnss_fix_)) {
      Eigen::Vector3d sigma = observation->noise_covariance_.diagonal().cwiseSqrt();
      const auto& reported = observation->gnss_fix_->position_std_dev;
      for (int axis = 0; axis < 3; ++axis)
        if (std::isfinite(reported[axis])) sigma[axis] = std::max(sigma[axis], reported[axis]);
      map_worker_->ObserveGnss(map_generation_,
                              {observation_time, observation->measurement_, sigma});
    }
    if (type == ObservationType::kGnss && !config_.gnss_position.enabled) continue;
    const auto before = filter_.state().nominal_state_;
    std::optional<Eigen::Vector3d> antenna;
    Eigen::Vector3d measurement, sigma;
    if (type == ObservationType::kGnss) {
      if (auto aligned = filter_.StateAt(observation_time))
        antenna =
            aligned->nominal_state_.p() +
            aligned->nominal_state_.q() * config_.gnss_to_imu.translation();
      measurement = observation->measurement_;
      sigma = observation->noise_covariance_.diagonal().cwiseSqrt();
    }
    const Observation* applied = nullptr;
    const auto result = filter_.Update(std::move(*observation), &applied);
    if (result == Result::kAccepted) {
      std::optional<MapGnssFix> fix;
      if (antenna) fix = MapGnssFix{observation_time, *antenna, measurement, sigma};
      ApplyNavigationCorrection(before, std::move(fix));
    }
    ReportUpdate(type, observation_time, result, before, applied);
    if (result == Result::kPredictionFailed) {
      LOG_EVERY_T(WARNING, 2.0) << "Historical state propagation failed; "
                                   "waiting for GNSS initialization";
      if (!finishing) ResetEstimation();
      return false;
    }
    if (result == Result::kOutsideHistory) {
      LOG_EVERY_T(WARNING, 2.0) << "Observation outside retained history";
    }
    if (result == Result::kInvalidObservation) {
      LOG_EVERY_T(WARNING, 2.0) << "Observation has no valid measurement model";
    }
  }
  return true;
}

bool LocFrontEnd::StartInitialization() {
  auto initialization = std::make_unique<Initialization>(config_);
  initialization->SetInputs(imu_history_, *gnss_processor_, *observation_queue_);
  initialization->SetFilter(filter_);
  initialization->SetLidarWorker(*lidar_);
  initialization->SetMapWorker(*map_worker_);
  if (!initialization->Init()) return false;
  initializer_ = std::move(initialization);
  return true;
}

void LocFrontEnd::ResetEstimation() {
  if (!initializer_ && filter_.has_state()) {
    if (map_worker_) map_worker_->Flush();
    PublishStates(true);
  }
  if (recorder_) recorder_->EndSession();
  if (visualizer_) visualizer_->ClearMaps();
  displayed_map_time_.reset();
  displayed_map_revision_ = 0;
  display_submap_updates_.clear();
  initializer_.reset();
  filter_.Reset();
  if (lidar_) lidar_->Reset();
  {
    std::lock_guard<std::mutex> lock(imu_input_mutex_);
    stationary_detector_.Reset();
    imu_history_.Clear();
  }
  {
    std::lock_guard<std::mutex> lock(gnss_input_mutex_);
    gnss_processor_->Reset();
    while (observation_queue_->Pop()) {}
    if (!StartInitialization()) RequestFinish();
  }
  map_generation_ = 0;
  waiting_for_first_map_ = false;
  stationary_ = false;
  zupt_time_ = last_submap_output_ = 0;
  gnss_diagnostics_.reset();
  lever_error_sum_.setZero();
  lever_error_squared_ = 0;
  lever_error_samples_ = 0;
  gnss_initialization_time_ = 0;
  gnss_accepted_ = gnss_rejected_ = lidar_accepted_ = update_report_time_ = 0;
  lidar_rejected_ = lidar_no_matches_ = 0;
  wheel_accepted_ = wheel_rejected_ = 0;
  zupt_accepted_ = 0;
  last_wheel_nis_ = 0;
  max_position_update_m_ = max_yaw_update_deg_ = last_gnss_nis_ = 0;
  last_gnss_residual_.setZero();
  last_gnss_sigma_.setZero();
}

void LocFrontEnd::ReportUpdate(ObservationType type, uint64_t timestamp,
                               ObservationUpdateResult result,
                               const NominalState& before,
                               const Observation* observation) {
  if (type == ObservationType::kStructuralGravity) {
    LOG_EVERY_T(INFO, 5) << "结构重力滤波更新: accepted="
        << (result == ObservationUpdateResult::kAccepted)
        << " timestamp_ns=" << timestamp
        << " nis=" << (observation ? observation->nis_ :
                        std::numeric_limits<double>::quiet_NaN());
    return;
  }
  if (!filter_.has_state() ||
      (type != ObservationType::kGnss && type != ObservationType::kLidar &&
       type != ObservationType::kWheelSpeed))
    return;
  if (type == ObservationType::kGnss) {
    if (result == ObservationUpdateResult::kAccepted)
      ++gnss_accepted_;
    else
      ++gnss_rejected_;
    if (observation) {
      last_gnss_nis_ = observation->nis_;
      last_gnss_sigma_ =
          observation->noise_covariance_.diagonal().cwiseMax(0).cwiseSqrt();
      if (auto aligned = filter_.StateAt(timestamp)) {
        last_gnss_residual_ =
            observation->measurement_ - aligned->nominal_state_.p() -
            aligned->nominal_state_.q() * config_.gnss_to_imu.translation();
        const auto& x = aligned->nominal_state_;
        GnssDiagnostics d;
        d.timestamp = timestamp;
        d.accepted = result == ObservationUpdateResult::kAccepted;
        d.stationary = stationary_;
        d.measurement_enu = observation->measurement_;
        d.imu_enu = x.p();
        d.predicted_antenna_enu =
            x.p() + x.q() * config_.gnss_to_imu.translation();
        d.residual_enu = last_gnss_residual_;
        d.observed_lever_imu = x.q().conjugate() * (d.measurement_enu - x.p());
        d.lever_error_imu =
            d.observed_lever_imu - config_.gnss_to_imu.translation();
        d.sigma = last_gnss_sigma_;
        d.nis = observation->nis_;
        gnss_diagnostics_ = d;
        lever_error_sum_ += d.lever_error_imu;
        lever_error_squared_ += d.residual_enu.squaredNorm();
        ++lever_error_samples_;
        if (recorder_ && recorder_->enabled()) recorder_->LogGnssDiagnostics(d);
        if (visualizer_)
          visualizer_->LogGnss(timestamp, d.measurement_enu,
                               d.predicted_antenna_enu);
      }
    }
  } else if (type == ObservationType::kWheelSpeed) {
    if (result == ObservationUpdateResult::kAccepted)
      ++wheel_accepted_;
    else
      ++wheel_rejected_;
    if (observation) last_wheel_nis_ = observation->nis_;
  } else if (result == ObservationUpdateResult::kAccepted)
    ++lidar_accepted_;
  else
    ++lidar_rejected_;
  const auto& after = filter_.state().nominal_state_;
  max_position_update_m_ =
      std::max(max_position_update_m_, (after.p() - before.p()).norm());
  auto yaw = [](const NominalState& s) {
    const auto r = s.q().toRotationMatrix();
    return std::atan2(r(1, 0), r(0, 0));
  };
  max_yaw_update_deg_ = std::max(
      max_yaw_update_deg_,
      std::abs(std::remainder(yaw(after) - yaw(before), 2 * std::acos(-1.))) *
          180 / std::acos(-1.));
  const auto time = filter_.state().timestamp_;
  if (update_report_time_ && time >= update_report_time_ &&
      time - update_report_time_ < 5'000'000'000ULL)
    return;
  const auto map = map_worker_ ? map_worker_->View(map_generation_) : nullptr;
  LOG(INFO) << "ENU 融合统计: timestamp_ns=" << time
            << " gnss_accepted=" << gnss_accepted_
            << " gnss_rejected=" << gnss_rejected_
            << " gnss_last_nis=" << last_gnss_nis_
            << " gnss_std_scale=" << config_.gnss_position.std_scale.transpose()
            << " gnss_prior_floor="
            << config_.gnss_position.prior_position_std_floor.transpose()
            << " gnss_post_residual_enu_m=" << last_gnss_residual_.transpose()
            << " gnss_effective_std_m=" << last_gnss_sigma_.transpose()
            << " lidar_accepted=" << lidar_accepted_
            << " lidar_rejected=" << lidar_rejected_
            << " lidar_no_matches=" << lidar_no_matches_
            << " wheel_accepted=" << wheel_accepted_
            << " wheel_rejected=" << wheel_rejected_
            << " wheel_last_nis=" << last_wheel_nis_
            << " wheel_scale=" << after.wheel_scale() << " wheel_scale_std="
            << std::sqrt(std::max(0., filter_.state().covariance_(
                                          StateLayout::ErrorWheelScale,
                                          StateLayout::ErrorWheelScale)))
            << " stationary=" << stationary_
            << " zupt_accepted=" << zupt_accepted_
            << " submaps=" << (map ? map->submap_count : 0)
            << " keyframes=" << (map ? map->keyframe_count : 0)
            << " lever_error_imu_mean_m="
            << (lever_error_sum_ / std::max<uint64_t>(1, lever_error_samples_))
                   .transpose()
            << " antenna_residual_rms_m="
            << (lever_error_samples_
                    ? std::sqrt(lever_error_squared_ / lever_error_samples_)
                    : NAN)
            << " lever_samples=" << lever_error_samples_
            << " bg_rad_s=" << after.bg().transpose()
            << " ba_mps2=" << after.ba().transpose() << " yaw_std_deg="
            << std::sqrt(std::max(0., filter_.state().covariance_(8, 8))) *
                   180 / std::acos(-1.)
            << " max_position_update_m=" << max_position_update_m_
            << " max_yaw_update_deg=" << max_yaw_update_deg_
            << " position_std_m="
            << filter_.state()
                   .covariance_.topLeftCorner<3, 3>()
                   .diagonal()
                   .cwiseMax(0)
                   .cwiseSqrt()
                   .transpose();
  update_report_time_ = time;
  max_position_update_m_ = max_yaw_update_deg_ = 0;
  lever_error_sum_.setZero();
  lever_error_squared_ = 0;
  lever_error_samples_ = 0;
}

void LocFrontEnd::PublishStates(bool force) {
  const auto time = filter_.state().timestamp_;
  if (map_worker_ &&
      (force || !last_submap_output_ || time - last_submap_output_ >= 500'000'000)) {
    auto updates = map_worker_->TakeChanges(map_generation_);
    for (auto& update : updates) {
      if (visualizer_ && visualizer_->enabled() &&
          config_.visualization.map_hz > 0)
        display_submap_updates_.insert_or_assign(update.id, update);
      if (recorder_ && recorder_->enabled())
        recorder_->LogSubmap(std::move(update));
    }
    last_submap_output_ = time;
  }
  if (map_worker_ && visualizer_ && visualizer_->enabled() &&
      config_.visualization.map_hz > 0) {
    const auto now = filter_.state().timestamp_;
    if (force || !displayed_map_time_ || now < *displayed_map_time_ ||
        now - *displayed_map_time_ >=
            uint64_t(1e9 / config_.visualization.map_hz)) {
      auto map = map_worker_->View(map_generation_);
      if (map && map->geometry && map->revision != displayed_map_revision_ &&
          visualizer_->LogMap(map->geometry, map->navigation))
        displayed_map_revision_ = map->revision;
      if (!display_submap_updates_.empty()) {
        std::vector<SubmapUpdate> updates;
        for (const auto& [id, update] : display_submap_updates_)
          updates.push_back(update);
        if (visualizer_->LogSubmaps(std::move(updates)))
          display_submap_updates_.clear();
      }
      displayed_map_time_ = now;
    }
  }
  if (const auto changed = filter_.TakeChangedTime(); changed) {
    if (visualizer_) visualizer_->LogStates(filter_.history(), *changed);
    if (recorder_)
      recorder_->LogStates(filter_.history(), *changed,
                           filter_.history().begin()->first);
  }
}
}  // namespace SLAM::Localization
