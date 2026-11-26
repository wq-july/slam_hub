#include "modules/initialization/initialization.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <system_error>
#include <utility>

#include "common/transform/coordinate.hpp"
#include "modules/imu/preintegration.hpp"
#include "modules/imu/stationary_detector.hpp"

namespace SLAM::Localization {
namespace {
constexpr size_t kInitializationImuCapacity = 100'000;
}  // namespace

Initialization::Initialization(const LocalizationConfig& config)
    : config_(config),
      optimizer_(config_),
      matching_(config_),
      window_duration_ns_(uint64_t(config.lio.window_duration_s * 1e9)) {}

Initialization::~Initialization() {
  RequestFinish();
  stop_.notify_one();
  if (thread_ && thread_->joinable()) thread_->join();
  if (retaining_observations_) {
    observations_->SetEvictionEnabled(true);
    lidar_->SetInputEvictionEnabled(true);
  }
}

void Initialization::SetInputs(
    const TimeBuffer<Imu, std::deque>& imus, GnssProcessor& gnss,
    TimeBuffer<Observation, std::multimap>& observations) {
  imus_ = &imus;
  gnss_ = &gnss;
  observations_ = &observations;
}

bool Initialization::Init() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (thread_ || !imus_ || !gnss_ || !observations_ || !lidar_ || !map_ || !filter_)
    return false;
  try {
    thread_ = std::make_unique<std::thread>(&Initialization::Run, this);
  } catch (const std::system_error& error) {
    LOG(ERROR) << "无法启动初始化线程: " << error.what();
    return false;
  }
  return true;
}

void Initialization::Run() {
  const auto& detector = StationaryDetector::GetInstance();
  while (!CheckFinishRequest()) {
    if (detector.Ready()) Process();
    if (IsInitialized() || stage() == InitializationStage::kFailed) break;
    std::unique_lock<std::mutex> lock(mutex_);
    stop_.wait_for(lock, std::chrono::milliseconds(10),
                   [this] { return CheckFinishRequest(); });
  }
  SetFinish();
}

void Initialization::Process() {
  if (IsInitialized() || stage() == InitializationStage::kFailed ||
      !imus_ || imus_->Size() == 0)
    return;
  if (stage() == InitializationStage::kStaticInitializing) {
    if (!StaticInitialize()) return;
    stage_ = InitializationStage::kDynamicInitializing;
  }
  DynamicInitialize();
}

bool Initialization::TakeResult(uint64_t& observation_start,
                                 uint64_t& map_generation,
                                 std::vector<SensorState>* states) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!IsInitialized() || result_taken_) return false;
  observation_start = observation_start_;
  map_generation = map_generation_;
  if (states) *states = std::move(optimized_states_);
  result_taken_ = true;
  return true;
}

std::optional<SensorState> Initialization::BootstrapState() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return bootstrap_state_;
}

bool Initialization::StaticInitialize() {
  const auto startup = StationaryDetector::GetInstance().StartupStatistics();
  if (!startup || !startup->motion_begin) return false;
  const auto& stats = *startup;
  const auto& imu = stats.last;
  const auto& samples = stats.samples;
  const double duration = (imu.meas_ts_ns - stats.begin) * 1e-9;
  const auto& lio = config_.lio;
  if (duration < lio.static_duration_s || samples.Count() < 2) return false;

  const auto acc = samples.Mean().head<3>();
  const auto gyro = samples.Mean().tail<3>();
  const auto variance = samples.Variance();
  const auto accel_variance = variance.head<3>();
  const auto gyro_variance = variance.tail<3>();
  auto gnss = gnss_->StaticStatistics();
  const Eigen::Vector3d gravity =
      config_.gravity.At(gnss.origin ? &gnss.origin->position : nullptr);
  if (accel_variance.sum() >
          lio.static_accel_std_limit * lio.static_accel_std_limit ||
      gyro_variance.sum() >
          std::pow(config_.stationary.gyro_std_limit_rad_s, 2) ||
      gyro.norm() > lio.static_gyro_limit ||
      std::abs(acc.norm() - gravity.norm()) >
          lio.static_accel_norm_tolerance)
    return false;

  const auto lidar = lidar_->StaticStatistics();
  SensorState state;
  state.timestamp_ = imu.meas_ts_ns;
  state.imu_ = imu;
  state.gravity_ = gravity;
  const bool has_structural_gravity = lidar.structural_gravity &&
                                      lidar.gravity_timestamp >= stats.begin &&
                                      lidar.gravity_timestamp <= imu.meas_ts_ns;
  const Eigen::Vector3d observed_up = has_structural_gravity
                                          ? lidar.structural_gravity->up
                                          : acc.normalized().eval();
  const Eigen::Quaterniond tilt =
      Eigen::Quaterniond::FromTwoVectors(observed_up, Eigen::Vector3d::UnitZ());
  const Eigen::Matrix3d rotation = tilt.toRotationMatrix();
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  state.nominal_state_.set_q(RotationExp({0, 0, -yaw}) * tilt);
  Eigen::Vector3d antenna = Eigen::Vector3d::Zero();
  if (gnss.origin &&
      !CoordinateTrans::GetInstance()->ProjectPosition(
          gnss.origin->position, gnss.origin->height_is_ellipsoidal, &antenna))
    return false;
  if (gnss.antenna_mean_enu) antenna = *gnss.antenna_mean_enu;
  state.nominal_state_.set_p(
      antenna - state.nominal_state_.q() * config_.gnss_to_imu.translation());
  state.nominal_state_.set_bg(gyro);
  state.nominal_state_.set_ba(
      acc + state.nominal_state_.q().conjugate() * state.gravity_);

  const auto& limits = config_.gnss_initialization;
  Eigen::Matrix<double, 9, 9> prior_covariance =
      Eigen::Matrix<double, 9, 9>::Zero();
  const Eigen::Vector3d up =
      state.nominal_state_.q().conjugate() * Eigen::Vector3d::UnitZ();
  const Eigen::Matrix3d tangent =
      Eigen::Matrix3d::Identity() - up * up.transpose();
  const Eigen::Matrix3d bias_cov =
      Eigen::Matrix3d::Identity() * std::pow(limits.accel_bias_std, 2);
  const Eigen::Matrix3d coupling = SkewMatrix(up) / state.gravity_.norm();
  // 用检测窗口数近似独立样本数，保留配置先验下限。
  const double effective_samples =
      std::max(1., double(samples.Count()) / StationaryDetector::kWindowSamples);
  const double tilt_variance =
      std::max(std::pow(limits.roll_pitch_std, 2),
               accel_variance.maxCoeff() /
                   (effective_samples * state.gravity_.squaredNorm()));
  prior_covariance.topLeftCorner<3, 3>() =
      tilt_variance * tangent + coupling * bias_cov * coupling.transpose();
  prior_covariance.block<3, 3>(0, 6) = coupling * bias_cov;
  prior_covariance.block<3, 3>(6, 0) = bias_cov * coupling.transpose();
  prior_covariance.block<3, 3>(3, 3) =
      (gyro_variance / effective_samples)
          .cwiseMax(std::pow(limits.gyro_bias_std, 2))
          .asDiagonal();
  prior_covariance.bottomRightCorner<3, 3>() = bias_cov;
  if (has_structural_gravity) {
    const auto& measurement = *lidar.structural_gravity;
    const auto basis = measurement.Tangent();
    const Eigen::Matrix3d direction_covariance =
        basis * measurement.covariance * basis.transpose();
    const Eigen::Matrix3d skew = SkewMatrix(up);
    prior_covariance.topLeftCorner<3, 3>() =
        skew * direction_covariance * skew.transpose();
    prior_covariance.bottomRightCorner<3, 3>() =
        gravity.squaredNorm() * direction_covariance;
    prior_covariance.bottomRightCorner<3, 3>().diagonal() +=
        (accel_variance / effective_samples).cwiseMax(1e-6);
    prior_covariance.block<3, 3>(0, 6) =
        gravity.norm() * skew * direction_covariance;
    prior_covariance.block<3, 3>(6, 0) =
        prior_covariance.block<3, 3>(0, 6).transpose();
  }
  state.covariance_.setIdentity();
  state.covariance_ *= .1;
  if (gnss.antenna_mean_enu) {
    const Eigen::Vector3d sigma =
        gnss.antenna_std_enu.cwiseMax(limits.position_std);
    state.covariance_.diagonal().head<3>() = sigma.array().square().matrix();
  }
  state.covariance_.block<9, 9>(StateLayout::ErrorRotation,
                                StateLayout::ErrorRotation) = prior_covariance;
  // 静止没有航向信息，沿重力方向保留大方差。
  state.covariance_.block<3, 3>(StateLayout::ErrorRotation,
                                StateLayout::ErrorRotation) +=
      up * up.transpose() * std::pow(std::acos(-1.), 2);
  state.nominal_state_.set_wheel_scale(config_.wheel_speed_scale);
  state.covariance_(StateLayout::ErrorWheelScale,
                    StateLayout::ErrorWheelScale) =
      config_.wheel_speed_scale_std * config_.wheel_speed_scale_std;

  LOG_EVERY_T(INFO, 5) << "静止倾角初值: structural_gravity="
                       << has_structural_gravity << " imu_ns=" << imu.meas_ts_ns
                       << " static_begin_ns=" << stats.begin
                       << " structure_ns=" << lidar.gravity_timestamp
                       << " ba_mps2=" << state.nominal_state_.ba().transpose();

  NoiseCovariance noise = NoiseCovariance::Zero();
  const double sigmas[] = {
      std::max(config_.imu_noise.gyro, lio.gyro_noise_floor),
      std::max(config_.imu_noise.accel, lio.accel_noise_floor),
      std::max(config_.imu_noise.gyro_bias, lio.gyro_walk_floor),
      std::max(config_.imu_noise.accel_bias, lio.accel_walk_floor)};
  for (int k = 0; k < 4; ++k)
    noise.block<3, 3>(3 * k, 3 * k)
        .diagonal()
        .setConstant(sigmas[k] * sigmas[k]);
  // 将单样本散布换算为连续时间白噪声谱密度，随机游走仍取设备标定。
  const double sample_period = duration / double(samples.Count() - 1);
  noise.diagonal().segment<3>(StateLayout::GyroNoise) =
      (gyro_variance * sample_period).cwiseMax(sigmas[0] * sigmas[0]);
  noise.diagonal().segment<3>(StateLayout::AccelNoise) =
      (accel_variance * sample_period).cwiseMax(sigmas[1] * sigmas[1]);
  noise(StateLayout::WheelScaleNoise, StateLayout::WheelScaleNoise) =
      config_.wheel_speed_scale_walk * config_.wheel_speed_scale_walk;

  static_state_ = state;
  process_noise_ = noise;
  lidar_position_std_ = lidar.position_std;
  lidar_rotation_std_ = lidar.rotation_std;
  if (lio.enable_initialization_optimization && !lidar.reference_frames.empty())
    static_reference_ = lidar.reference_frames.front();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    bootstrap_state_ = state;
  }
  LOG(INFO) << "运动初始化开始: static_end_ns=" << state.timestamp_
            << " motion_ns=" << *stats.motion_begin
            << " graph_enabled=" << config_.lio.enable_initialization_optimization;
  return true;
}

void Initialization::DynamicInitialize() {
  const auto latest_imu_time = imus_->LatestTime();
  if (!latest_imu_time) return;
  if (config_.lio.enable_initialization_optimization)
    InitializeWithGraphOptimization(*latest_imu_time);
  else
    InitializeWithFilterOnly(*latest_imu_time);
}

void Initialization::InitializeWithGraphOptimization(uint64_t latest_imu_time) {
  const auto t0 = static_state_.timestamp_;
  const auto oldest = imus_->OldestTime();
  if (!oldest || *oldest > t0) {
    LOG(WARNING) << "初始化起点已超出 IMU 历史: static_end_ns=" << t0;
    stage_ = InitializationStage::kFailed;
    return;
  }
  const bool filter_started = filter_->has_state();
  while (auto observation = observations_->PopIf(
             [latest_imu_time](uint64_t time) { return time <= latest_imu_time; })) {
    const auto time = observation->timestamp_;
    if (time <= t0) continue;
    if (observation->type_ == ObservationType::kGnss)
      last_gnss_ = std::max(last_gnss_, time);
    if (observation->lidar_ && observation->lidar_->frame)
      last_lidar_ = std::max(last_lidar_, time);
    auto it = window_observations_.emplace(time, std::move(*observation));
    if (filter_started && (!PredictThrough(time) || !UpdateFilter(it->second))) {
      stage_ = InitializationStage::kFailed;
      return;
    }
  }

  if (!filter_started) {
    if (!InitializeHeading()) {
      LOG_EVERY_T(INFO, 5) << "初始化等待：GNSS 差分基线不足";
      return;
    }
    *filter_ = Filter(kInitializationImuCapacity);
    if (!filter_->SetNoiseCovariance(process_noise_) ||
        !filter_->SetInitialState(static_state_, t0)) {
      stage_ = InitializationStage::kFailed;
      return;
    }
    if (static_reference_) {
      matching_.Insert(*static_reference_, static_state_.nominal_state_);
      last_map_position_ = static_state_.nominal_state_.p();
    }
    for (const auto& [time, observation] : window_observations_) {
      if (!PredictThrough(time) || !UpdateFilter(observation)) {
        stage_ = InitializationStage::kFailed;
        return;
      }
    }
  }
  if (!PredictThrough(latest_imu_time)) {
    stage_ = InitializationStage::kFailed;
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    bootstrap_state_ = filter_->state();
  }

  // 采集和滤波可以从静止末帧持续进行，图只使用一个有界窗口。
  const auto covered = std::min({latest_imu_time, last_gnss_, last_lidar_});
  const auto target = t0 + window_duration_ns_;
  if (covered < target || covered <= attempted_end_) return;
  const bool require_heading = config_.gnss_initialization.heading_min_speed_mps > 0;
  const auto end = require_heading || attempted_end_ ? covered : target;
  const auto begin = end - window_duration_ns_;
  const Observation* heading = require_heading ? ReliableVelocity(begin, end) : nullptr;
  if (require_heading && !heading) {
    LOG_EVERY_T(INFO, 5) << "联合初始化等待：窗口内缺少连续可靠的 ENU 航向";
    return;
  }
  std::vector<SensorState> states;
  if (begin == t0) states.push_back(static_state_);
  auto imu_begin = begin;
  size_t gnss_count = 0, lidar_count = 0;
  std::vector<const Observation*> positions;
  for (auto it = window_observations_.lower_bound(begin);
       it != window_observations_.end() && it->first <= end; ++it) {
    const auto time = it->first;
    const auto& observation = it->second;
    if (observation.lidar_ && observation.lidar_->frame) {
      ++lidar_count;
      imu_begin = std::min(imu_begin, observation.lidar_->frame->scan_begin);
    } else if (observation.type_ == ObservationType::kGnss) {
      ++gnss_count;
      positions.push_back(&observation);
    } else if (observation.type_ != ObservationType::kGnssVelocity) {
      continue;
    }
    if (!states.empty() && time == states.back().timestamp_) continue;
    const auto state = filter_->StateAt(time);
    if (!state) {
      stage_ = InitializationStage::kFailed;
      return;
    }
    states.push_back(*state);
  }
  if (lidar_count < 2 || gnss_count < config_.gnss_initialization.min_good_samples) {
    attempted_end_ = end;
    return;
  }
  attempted_end_ = end;
  std::optional<SensorState> propagated_prior;
  if (states.front().timestamp_ != t0) {
    const auto first = states.front().timestamp_;
    const auto samples = SliceImu(
        imus_->Range(t0, first, TimeRange::kBracketed), t0, first);
    PreintegratedImu relative;
    const auto& nominal = static_state_.nominal_state_;
    if (!relative.Integrate(samples, nominal.bg(), nominal.ba(),
                            config_.lio.gyro_noise_floor,
                            config_.lio.accel_noise_floor)) {
      stage_ = InitializationStage::kFailed;
      return;
    }
    propagated_prior = static_state_;
    propagated_prior->nominal_state_.set_q(nominal.q() * relative.rotation);
    propagated_prior->timestamp_ = first;
    propagated_prior->imu_ = states.front().imu_;
    Eigen::Matrix<double, 9, 9> transition =
        Eigen::Matrix<double, 9, 9>::Identity();
    transition.topLeftCorner<3, 3>() =
        relative.rotation.toRotationMatrix().transpose();
    transition.block<3, 3>(0, 3) = relative.bias_jacobian.block<3, 3>(6, 0);
    auto prior = propagated_prior->covariance_.block<9, 9>(
        StateLayout::ErrorRotation, StateLayout::ErrorRotation);
    prior = (transition * prior * transition.transpose()).eval();
    prior.topLeftCorner<3, 3>() += relative.covariance.bottomRightCorner<3, 3>();
    prior.block<3, 3>(3, 3).diagonal() += process_noise_.diagonal()
        .segment<3>(StateLayout::GyroBiasNoise) * relative.dt;
    prior.bottomRightCorner<3, 3>().diagonal() += process_noise_.diagonal()
        .segment<3>(StateLayout::AccelBiasNoise) * relative.dt;
  }

  double course = 0, course_std = 0;
  if (heading) {
    const auto seed = filter_->StateAt(heading->timestamp_);
    if (!seed) return;
    const Eigen::Vector3d forward =
        seed->nominal_state_.q() * config_.wheel_speed_axis;
    const Eigen::Vector2d velocity = heading->measurement_.head<2>();
    course = std::atan2(velocity.y(), velocity.x());
    const Eigen::Vector2d jac(-velocity.y(), velocity.x());
    course_std = std::sqrt(jac.dot(
        heading->noise_covariance_.topLeftCorner<2, 2>() * jac)) /
        velocity.squaredNorm();
    const auto yaw_correction = RotationExp(
        {0., 0., course - std::atan2(forward.y(), forward.x())});
    const Eigen::Vector3d lever = config_.gnss_to_imu.translation();
    auto right = std::next(positions.begin());
    for (auto& state : states) {
      auto& nominal = state.nominal_state_;
      const Eigen::Quaterniond previous = nominal.q();
      nominal.set_q(yaw_correction * previous);
      if (state.timestamp_ == t0) {
        nominal.set_p(nominal.p() + previous * lever - nominal.q() * lever);
        continue;
      }
      if (positions.size() < 2) continue;
      while (std::next(right) != positions.end() &&
             (*right)->timestamp_ < state.timestamp_)
        ++right;
      const auto& a = **std::prev(right);
      const auto& b = **right;
      const double dt = (b.timestamp_ - a.timestamp_) * 1e-9;
      const double offset = (int64_t(state.timestamp_) - int64_t(a.timestamp_)) * 1e-9;
      const Eigen::Vector3d antenna_velocity = (b.measurement_ - a.measurement_) / dt;
      nominal.set_p(a.measurement_ + offset * antenna_velocity - nominal.q() * lever);
      nominal.set_v(antenna_velocity -
          nominal.q() * (state.imu_.gyr - nominal.bg()).cross(lever));
    }
    LOG(INFO) << "短窗航向重置: time_ns=" << heading->timestamp_
              << " speed_mps=" << velocity.norm()
              << " course_deg=" << course * 180 / std::acos(-1.)
              << " correction_deg=" << RotationLog(yaw_correction).z() * 180 / std::acos(-1.);
  }
  const auto graph_end = states.back().timestamp_;
  const auto graph_imus = imus_->Range(imu_begin, graph_end, TimeRange::kBracketed);
  RetainObservations();

  const auto start = std::chrono::steady_clock::now();
  std::vector<MapKeyframe> keyframes;
  bool solved = optimizer_.Solve(
      states, window_observations_, graph_imus, process_noise_,
      !propagated_prior && static_reference_ ? &*static_reference_ : nullptr,
      lidar_position_std_, lidar_rotation_std_, keyframes,
      propagated_prior ? &*propagated_prior : nullptr);
  if (solved && heading) {
    const auto node = std::lower_bound(states.begin(), states.end(), heading->timestamp_,
        [](const SensorState& state, uint64_t time) { return state.timestamp_ < time; });
    const Eigen::Vector3d forward =
        node->nominal_state_.q() * config_.wheel_speed_axis;
    const double error = std::abs(std::remainder(
        std::atan2(forward.y(), forward.x()) - course, 2 * std::acos(-1.)));
    solved = error <= std::min(config_.gnss_initialization.max_heading_std,
                              std::max(.0872664625997165, 3 * course_std));
    LOG(INFO) << "短窗航向检查: error_deg=" << error * 180 / std::acos(-1.)
              << " pass=" << solved;
  }
  LOG(INFO) << "初始化图优化耗时: configured_s=" << config_.lio.window_duration_s
            << " span_s=" << (graph_end - states.front().timestamp_) * 1e-9
            << " nodes=" << states.size() << " imus=" << graph_imus.size()
            << " solve_ms="
            << std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - start).count()
            << " success=" << solved;
  if (solved) Commit(std::move(states), std::move(keyframes), graph_imus);
}

void Initialization::InitializeWithFilterOnly(uint64_t latest_imu_time) {
  using Result = ObservationUpdateResult;
  // 1. 滤波器还没有状态
  if (!filter_->has_state()) {
    const auto oldest = imus_->OldestTime();
    *filter_ = Filter(kInitializationImuCapacity);
    if (!oldest || *oldest > static_state_.timestamp_ ||
        !filter_->SetNoiseCovariance(process_noise_) ||
        !filter_->SetInitialState(static_state_, static_state_.timestamp_)) {
      stage_ = InitializationStage::kFailed;
      return;
    }
  }
  while (auto observation = observations_->PopIf(
             [latest_imu_time](uint64_t time) { return time <= latest_imu_time; })) {
    const auto time = observation->timestamp_;
    if (time <= filter_->history().begin()->first) continue;
    if (observation->lidar_) {
      window_observations_.emplace(time, std::move(*observation));
      continue;
    }
    const auto type = observation->type_;
    if (!PredictThrough(time)) {
      stage_ = InitializationStage::kFailed;
      return;
    }
    const bool ok = type == ObservationType::kGnss && !confirmed_heading_time_
        ? UpdateEnuHeading(*observation)
        : (type == ObservationType::kGnss && !config_.gnss_position.enabled) ||
              filter_->Update(std::move(*observation)) != Result::kPredictionFailed;
    if (!ok) {
      stage_ = InitializationStage::kFailed;
      return;
    }
  }
  if (!PredictThrough(latest_imu_time)) {
    stage_ = InitializationStage::kFailed;
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    bootstrap_state_ = filter_->state();
  }

  // 航向尚未收敛时暂存短段扫描，避免早期位姿写进正式地图。
  const auto earliest =
      latest_imu_time > 2'000'000'000 ? latest_imu_time - 2'000'000'000 : 0;
  const auto keep_from = std::max(earliest, confirmed_heading_time_);
  window_observations_.erase(window_observations_.begin(),
                             window_observations_.lower_bound(keep_from));
  if (!confirmed_heading_time_) return;
  std::vector<MapKeyframe> keyframes;
  for (const auto& [time, observation] : window_observations_) {
    const auto state = filter_->StateAt(time);
    if (!state || !observation.lidar_->frame ||
        observation.lidar_->frame->scan_begin < confirmed_heading_time_)
      continue;
    auto frame = matching_.Prepare(observation.lidar_->frame->raw,
                                    imus_->Around(time, 256), *state);
    if (!frame) continue;
    frame->raw.reset();
    keyframes.push_back({std::make_shared<const LidarFrame>(std::move(*frame)),
                         StatePose(state->nominal_state_)});
  }
  if (keyframes.empty()) return;
  RetainObservations();
  Commit({filter_->state()}, std::move(keyframes), {});
}

bool Initialization::UpdateEnuHeading(const Observation& position) {
  using Result = ObservationUpdateResult;
  const auto time = position.timestamp_;
  const auto state = filter_->StateAt(time);
  if (!state) return true;
  const auto& limits = config_.gnss_initialization;
  const auto& nominal = state->nominal_state_;
  const Eigen::Vector3d forward = nominal.q() * config_.wheel_speed_axis;
  if ((state->imu_.gyr - nominal.bg()).norm() > limits.heading_max_angular_speed_rad_s ||
      nominal.v().dot(forward) < .3) {
    heading_start_.reset();
    return true;
  }
  const auto previous_time = std::exchange(previous_heading_fix_, time);
  if (!heading_start_ || time <= heading_start_->timestamp_ ||
      time - previous_time > limits.max_gnss_gap_ns ||
      time - heading_start_->timestamp_ > 8'000'000'000) {
    heading_start_ = position;
    return true;
  }
  const auto& start = *heading_start_;
  const auto span = time - start.timestamp_;
  if (span < limits.min_good_duration_ns) return true;
  const Eigen::Vector2d delta = (position.measurement_ - start.measurement_).head<2>();
  const double distance = delta.norm();
  if (distance < 1.) return true;

  // 航向不确定度使用至少接收机报告的精度，GNSS 融合增权不提高差分置信度。
  const auto covariance = [](const Observation& fix) {
    Eigen::Matrix3d noise = fix.noise_covariance_;
    if (fix.gnss_fix_) {
      const auto& sigma = fix.gnss_fix_->position_std_dev;
      for (int axis = 0; axis < 3; ++axis)
        if (std::isfinite(sigma[axis]) && sigma[axis] > 0)
          noise(axis, axis) = std::max(noise(axis, axis), sigma[axis] * sigma[axis]);
    }
    return noise;
  };
  const Eigen::Matrix3d start_noise = covariance(start), end_noise = covariance(position);
  const Eigen::Vector3d jac =
      Eigen::Vector3d(-delta.y(), delta.x(), 0.) / delta.squaredNorm();
  const double variance = jac.dot((start_noise + end_noise) * jac) +
                          std::pow(.5 * std::acos(-1.) / 180., 2);
  const double sigma = std::sqrt(variance);
  if (sigma > (enu_heading_seeded_ ? 1. : 2.) * limits.max_heading_std)
    return true;

  const auto first = filter_->StateAt(start.timestamp_);
  const auto middle = filter_->StateAt(start.timestamp_ + span / 2);
  if (!first || !middle) {
    heading_start_ = position;
    return true;
  }
  const auto inverse = nominal.q().conjugate();
  if (RotationLog(inverse * first->nominal_state_.q()).norm() > limits.max_heading_std) {
    heading_start_ = position;
    return true;
  }
  const Eigen::Vector3d lever = config_.gnss_to_imu.translation();
  // 在终点状态中预测区间中点的车辆方向，补偿首尾天线杆臂变化。
  const Eigen::Vector3d direction =
      distance * (inverse * middle->nominal_state_.q() * config_.wheel_speed_axis) +
      lever - inverse * first->nominal_state_.q() * lever;
  Observation observation;
  observation.type_ = ObservationType::kGnssPositionHeading;
  observation.timestamp_ = time;
  observation.measurement_ = Eigen::Vector4d(
      position.measurement_.x(), position.measurement_.y(), position.measurement_.z(),
      std::atan2(delta.y(), delta.x()));
  observation.noise_covariance_ = Eigen::Matrix4d::Zero();
  observation.noise_covariance_.topLeftCorner<3, 3>() = end_noise;
  observation.noise_covariance_.topRightCorner<3, 1>() = end_noise * jac;
  observation.noise_covariance_.bottomLeftCorner<1, 3>() = jac.transpose() * end_noise;
  observation.noise_covariance_(3, 3) = variance;
  observation.max_nis_ = position.max_nis_;
  observation.prior_position_std_floor_ = position.prior_position_std_floor_;
  observation.linearize_ = [position_model = position.linearize_, direction](
      const NominalState& x, const Eigen::VectorXd& z, Eigen::VectorXd& residual,
      ObservationMatrix& h) {
    if (!position_model(x, z.head<3>(), residual, h)) return false;
    const Eigen::Matrix3d rotation = x.q().toRotationMatrix();
    const Eigen::Vector3d d = rotation * direction;
    if (d.head<2>().squaredNorm() < 1e-6) return false;
    const Eigen::RowVector3d g =
        Eigen::RowVector3d(-d.y(), d.x(), 0.) / d.head<2>().squaredNorm();
    residual.conservativeResize(4);
    residual[3] = std::remainder(z[3] - std::atan2(d.y(), d.x()), 2 * std::acos(-1.));
    h.conservativeResize(4, Eigen::NoChange);
    h.row(3).setZero();
    h.block<1, 3>(3, StateLayout::ErrorRotation) =
        -g * rotation * SkewMatrix(direction);
    return true;
  };
  heading_start_.reset();

  const double degrees = 180. / std::acos(-1.);
  if (!enu_heading_seeded_) {
    if (!SeedEnuHeading(*state, observation, direction)) return false;
    enu_heading_seeded_ = true;
    LOG(INFO) << "ENU 差分航向初值: timestamp_ns=" << time << " baseline_m=" << distance
              << " std_deg=" << sigma * degrees;
    return true;
  }
  const Observation* applied = nullptr;
  const Eigen::Vector3d predicted = nominal.q() * direction;
  const double heading_error = std::remainder(
      observation.measurement_[3] - std::atan2(predicted.y(), predicted.x()),
      2 * std::acos(-1.));
  const auto result = filter_->Update(std::move(observation), &applied);
  if (result == Result::kPredictionFailed) return false;
  if (result == Result::kAccepted && applied) {
    const auto posterior = filter_->StateAt(time);
    if (!posterior) return false;
    const Eigen::Vector3d up = posterior->nominal_state_.q().conjugate() *
                              Eigen::Vector3d::UnitZ();
    const double yaw_variance = up.dot(posterior->covariance_.block<3, 3>(
        StateLayout::ErrorRotation, StateLayout::ErrorRotation) * up);
    if (std::abs(heading_error) <= limits.max_heading_std &&
        yaw_variance <= std::pow(limits.max_heading_std, 2))
      confirmed_heading_time_ = time;
  }
  LOG(INFO) << "ENU 差分航向更新: timestamp_ns=" << time << " baseline_m=" << distance
            << " std_deg=" << sigma * degrees
            << " innovation_deg=" << heading_error * degrees
            << " nis=" << (applied ? applied->nis_ : -1.)
            << " accepted=" << (result == Result::kAccepted)
            << " confirmed=" << (confirmed_heading_time_ != 0);
  return true;
}

bool Initialization::SeedEnuHeading(SensorState state,
                                    const Observation& observation,
                                    const Eigen::Vector3d& direction) {
  auto& nominal = state.nominal_state_;
  const Eigen::Vector3d predicted = nominal.q() * direction;
  const double correction = observation.measurement_[3] -
                            std::atan2(predicted.y(), predicted.x());
  const Eigen::Quaterniond rotation = RotationExp({0, 0, correction});
  nominal.set_q(rotation * nominal.q());
  nominal.set_v(rotation * nominal.v());
  const Eigen::Vector3d lever = config_.gnss_to_imu.translation();
  nominal.set_p(observation.measurement_.head<3>() - nominal.q() * lever);

  constexpr int p = StateLayout::ErrorPosition;
  constexpr int v = StateLayout::ErrorVelocity;
  constexpr int q = StateLayout::ErrorRotation;
  const Eigen::Vector3d up = nominal.q().conjugate() * Eigen::Vector3d::UnitZ();
  const Eigen::Matrix3d lever_jac = nominal.q().toRotationMatrix() * SkewMatrix(lever);
  Covariance transition = Covariance::Identity();
  transition.block<3, 3>(q, q) -= up * up.transpose();
  transition.middleRows<3>(p).setZero();
  transition.block<3, 3>(p, q) = lever_jac * transition.block<3, 3>(q, q);
  transition.block<3, 3>(v, v) = rotation.toRotationMatrix();
  Eigen::Matrix<double, StateLayout::ErrorStateDim, 4> noise =
      Eigen::Matrix<double, StateLayout::ErrorStateDim, 4>::Zero();
  noise.block<3, 3>(p, 0).setIdentity();
  noise.block<3, 1>(p, 3) = lever_jac * up;
  noise.block<3, 1>(v, 3) = Eigen::Vector3d::UnitZ().cross(nominal.v());
  noise.block<3, 1>(q, 3) = up;
  state.covariance_ = (transition * state.covariance_ * transition.transpose() +
      noise * observation.noise_covariance_ * noise.transpose()).eval();
  state.covariance_.block<3, 3>(v, v).diagonal() +=
      config_.gnss_initialization.velocity_std.array().square().matrix();
  state.covariance_ = (.5 * (state.covariance_ + state.covariance_.transpose())).eval();
  return filter_->SetInitialState(state, state.timestamp_);
}

void Initialization::RetainObservations() {
  if (retaining_observations_) return;
  observations_->SetEvictionEnabled(false);
  lidar_->SetInputEvictionEnabled(false);
  retaining_observations_ = true;
}

void Initialization::Commit(std::vector<SensorState> states,
                            std::vector<MapKeyframe> keyframes,
                            const std::vector<Imu>& graph_imus) {
  if (CheckFinishRequest()) return;
  lidar_->PauseDispatch(true);
  lidar_->Flush();
  if (!ReplayAndCommit(states, std::move(keyframes), graph_imus)) {
    lidar_->PauseDispatch(false);
    stage_ = InitializationStage::kFailed;
    return;
  }
  observation_start_ = states.back().timestamp_;
  optimized_states_ = std::move(states);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    bootstrap_state_ = filter_->state();
  }
  stage_ = InitializationStage::kInitialized;
}

const Observation* Initialization::ReliableVelocity(uint64_t begin,
                                                     uint64_t end) const {
  const auto& config = config_.gnss_initialization;
  const Observation* heading = nullptr;
  uint64_t first = 0, previous = 0;
  double reference_yaw = 0;
  size_t count = 0;
  for (auto it = window_observations_.lower_bound(begin);
       it != window_observations_.end() && it->first <= end; ++it) {
    const auto& observation = it->second;
    if (observation.type_ != ObservationType::kGnssVelocity) continue;
    const auto state = filter_->StateAt(it->first);
    const Eigen::Vector2d velocity = observation.measurement_.head<2>();
    const Eigen::Vector2d jac(-velocity.y(), velocity.x());
    const double speed = velocity.norm();
    const double sigma = speed > 0 ? std::sqrt(jac.dot(
        observation.noise_covariance_.topLeftCorner<2, 2>() * jac)) /
        velocity.squaredNorm() : config.max_heading_std;
    if (!state || speed <= 1e-3 || speed < config.heading_min_speed_mps ||
        sigma > config.max_heading_std ||
        (state->imu_.gyr - state->nominal_state_.bg()).norm() >
            config.heading_max_angular_speed_rad_s) {
      count = 0;
      heading = nullptr;
      continue;
    }
    const double yaw = std::atan2(velocity.y(), velocity.x());
    if (count == 0 || it->first - previous > config.max_gnss_gap_ns ||
        std::abs(std::remainder(yaw - reference_yaw, 2 * std::acos(-1.))) >
            config.max_heading_std) {
      reference_yaw = yaw;
      first = it->first;
      count = 0;
      heading = nullptr;
    }
    previous = it->first;
    if (++count >= config.min_good_samples &&
        it->first - first >= config.min_good_duration_ns)
      heading = &observation;
  }
  return heading;
}

bool Initialization::InitializeHeading() {
  const Observation* first = nullptr;
  for (const auto& [time, observation] : window_observations_) {
    if (observation.type_ != ObservationType::kGnss ||
        observation.measurement_.size() != 3)
      continue;
    if (!first) {
      first = &observation;
      continue;
    }
    const Eigen::Vector2d delta =
        (observation.measurement_ - first->measurement_).head<2>();
    // 起步只需粗航向。点距接近定位散布时保留首帧，等基线拉开。
    const double reported = observation.gnss_fix_
        ? observation.gnss_fix_->position_std_dev.head<2>().norm() : 0.;
    const double baseline =
        std::isfinite(reported) ? std::clamp(reported, .3, 2.) : .3;
    if (delta.norm() < baseline) continue;
    const auto t0 = static_state_.timestamp_;
    const auto middle = first->timestamp_ + (time - first->timestamp_) / 2;
    const auto samples = imus_->Range(t0, time, TimeRange::kBracketed);
    auto& nominal = static_state_.nominal_state_;
    const auto rotation_at =
        [&](uint64_t stamp) -> std::optional<Eigen::Quaterniond> {
      PreintegratedImu relative;
      if (!relative.Integrate(SliceImu(samples, t0, stamp), nominal.bg(),
                              nominal.ba(), config_.lio.gyro_noise_floor,
                              config_.lio.accel_noise_floor))
        return std::nullopt;
      return nominal.q() * relative.rotation;
    };
    const auto at_middle = rotation_at(middle);
    const auto at_first = rotation_at(first->timestamp_);
    const auto at_second = rotation_at(time);
    if (!at_middle || !at_first || !at_second) {
      stage_ = InitializationStage::kFailed;
      return false;
    }
    const Eigen::Vector3d direction = *at_middle * config_.wheel_speed_axis;
    const Eigen::Vector2d forward = direction.head<2>().normalized();
    const Eigen::Vector3d lever = config_.gnss_to_imu.translation();
    const Eigen::Vector3d lever_delta = *at_second * lever - *at_first * lever;
    const double lateral =
        Eigen::Vector2d(-forward.y(), forward.x()).dot(lever_delta.head<2>());
    if (std::abs(lateral) >= delta.norm()) continue;
    // 天线在转动时也会横移，从差分航向中扣除这部分方向变化。
    const double yaw = std::atan2(delta.y(), delta.x()) -
                       std::atan2(forward.y(), forward.x()) -
                       std::asin(lateral / delta.norm());
    const Eigen::Quaterniond rotation = RotationExp({0., 0., yaw}) * nominal.q();
    nominal.set_p(nominal.p() + nominal.q() * lever - rotation * lever);
    nominal.set_q(rotation);
    LOG(INFO) << "GNSS 位置差分构造初始航向: timestamp_ns=" << time
              << " baseline_m=" << delta.norm()
              << " yaw_deg=" << yaw * 180 / std::acos(-1.);
    return true;
  }
  return false;
}

bool Initialization::PredictThrough(uint64_t timestamp) {
  const auto current = filter_->state().timestamp_;
  if (current >= timestamp) return true;
  for (const auto& imu : imus_->Range(current, timestamp, TimeRange::kBracketed))
    if (imu.meas_ts_ns > current && !filter_->Predict(imu)) return false;
  return filter_->state().timestamp_ >= timestamp;
}

bool Initialization::UpdateFilter(const Observation& input,
                                   std::vector<MapKeyframe>* keyframes) {
  using Result = ObservationUpdateResult;
  const auto time = input.timestamp_;
  if (!input.lidar_) {
    if (input.type_ != ObservationType::kGnss)
      return filter_->Update(input) != Result::kPredictionFailed;

    auto observation = input;
    const auto before = StatePose(filter_->state().nominal_state_);
    if (keyframes && config_.lio.enable_initialization_optimization) {
      // 交接阶段逐步吸收绝对位置，避免图末的紧协方差与缓存地图
      // 将连续的可信 GNSS 修正挡在创新门限之外。
      const Eigen::Vector3d sigma =
          observation.noise_covariance_.diagonal().cwiseSqrt();
      observation.prior_position_std_floor_ =
          observation.prior_position_std_floor_.cwiseMax(sigma.cwiseMin(10.));
    }
    const auto outcome = filter_->Update(std::move(observation));
    if (outcome == Result::kAccepted) {
      last_accepted_gnss_ = std::max(last_accepted_gnss_, time);
      const Eigen::Isometry3d correction =
          StatePose(filter_->state().nominal_state_) * before.inverse();
      matching_.ApplyWorldCorrection(correction);
      if (last_map_position_)
        last_map_position_ = correction * *last_map_position_;
    }
    return outcome != Result::kPredictionFailed;
  }
  auto prediction = filter_->StateAt(time);
  if (!prediction || !input.lidar_->frame) return false;
  auto frame = matching_.Prepare(input.lidar_->frame->raw,
                                  imus_->Around(time, 256), *prediction);
  if (!frame) return true;
  if (frame->structural_gravity) {
    const auto outcome = filter_->Update(
        StructuralGravity::MakeObservation(time, *frame->structural_gravity));
    if (outcome == Result::kPredictionFailed) return false;
    prediction = filter_->StateAt(time);
    if (!prediction) return false;
  }
  if (last_map_position_) {
    auto observation = matching_.MakeObservation(
        *frame, prediction->nominal_state_, nullptr, lidar_position_std_,
        lidar_rotation_std_);
    const auto outcome = filter_->Update(std::move(observation));
    if (outcome == Result::kPredictionFailed) return false;
    const bool gnss_recent = last_accepted_gnss_ && time >= last_accepted_gnss_ &&
        time - last_accepted_gnss_ <= config_.gnss_initialization.max_gnss_gap_ns;
    const double separation =
        (prediction->nominal_state_.p() - *last_map_position_).norm();
    if (outcome != Result::kAccepted &&
        (!gnss_recent || separation < 2 * config_.lio.correspondence_distance_m))
      return true;
  }
  const auto state = filter_->StateAt(time);
  if (!state) return false;
  matching_.Insert(*frame, state->nominal_state_);
  last_map_position_ = state->nominal_state_.p();
  if (keyframes) {
    frame->raw.reset();
    keyframes->push_back({std::make_shared<const LidarFrame>(std::move(*frame)),
                          StatePose(state->nominal_state_)});
  }
  return true;
}

bool Initialization::ReplayAndCommit(const std::vector<SensorState>& states,
                                     std::vector<MapKeyframe> keyframes,
                                     const std::vector<Imu>& graph_imus) {
  const auto start = std::chrono::steady_clock::now();
  const auto replay_end = imus_->LatestTime();
  if (!replay_end) return false;
  const auto state_time = states.back().timestamp_;
  const auto pending = lidar_->PendingClouds(state_time, *replay_end);
  while (auto observation = observations_->PopIf(
             [replay_end](uint64_t time) { return time <= *replay_end; })) {
    if (observation->timestamp_ > state_time)
      window_observations_.emplace(observation->timestamp_, std::move(*observation));
  }
  for (const auto& cloud : pending) {
    const auto time = cloud->meas_ts_ns;
    const auto [begin, end] = window_observations_.equal_range(time);
    if (std::any_of(begin, end, [](const auto& entry) {
          return bool(entry.second.lidar_);
        }))
      continue;
    auto frame = std::make_shared<LidarFrame>();
    frame->timestamp = time;
    frame->raw = cloud;
    Observation observation;
    observation.timestamp_ = time;
    observation.type_ = ObservationType::kLidar;
    observation.lidar_ = std::make_shared<const LidarObservationData>(
        LidarObservationData{std::move(frame)});
    window_observations_.emplace(time, std::move(observation));
  }

  *filter_ = Filter();
  if (!filter_->SetNoiseCovariance(process_noise_) ||
      !filter_->SetInitialState(states.back(), state_time))
    return false;
  matching_.Reset();
  last_map_position_.reset();
  last_accepted_gnss_ = 0;
  for (const auto& keyframe : keyframes) {
    NominalState pose;
    pose.set_p(keyframe.pose.translation());
    pose.set_q(Eigen::Quaterniond(keyframe.pose.linear()));
    matching_.Insert(*keyframe.frame, pose);
    last_map_position_ = pose.p();
  }
  size_t replayed = 0;
  for (auto it = window_observations_.upper_bound(state_time);
       it != window_observations_.end() && it->first <= *replay_end; ++it) {
    if (!config_.lio.enable_initialization_optimization &&
        it->second.type_ == ObservationType::kGnss && !config_.gnss_position.enabled)
      continue;
    if (!PredictThrough(it->first) || !UpdateFilter(it->second, &keyframes))
      return false;
    ++replayed;
  }
  if (!PredictThrough(*replay_end)) return false;
  if (!graph_imus.empty()) filter_->MergeOptimizedHistory(states, graph_imus);
  map_generation_ = map_->Begin(true, std::move(keyframes));
  map_->Flush();
  if (!map_->View(map_generation_)) return false;
  if (!pending.empty()) lidar_->DiscardThrough(pending.back()->meas_ts_ns);
  LOG(INFO) << "初始化交接耗时: merge_ms="
            << std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - start).count()
            << " state_time_ns=" << state_time << " replay_end_ns=" << *replay_end
            << " observations=" << replayed
            << " last_accepted_gnss_ns=" << last_accepted_gnss_;
  return true;
}

}  // namespace SLAM::Localization
