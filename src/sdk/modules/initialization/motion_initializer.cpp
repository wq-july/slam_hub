#include "modules/initialization/motion_initializer.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <cmath>

namespace SLAM::Localization {
namespace {
constexpr size_t kMotionImuCapacity = 32'768;
constexpr size_t kMotionImuTrimBatch = 256;
constexpr uint64_t kHeadingDifferenceHistoryNs = 3'000'000'000ULL;
uint64_t NodeInterval(const LioConfig& config) {
  // 为静止锚点和末端 IMU 节点留空间，两个异步观测流各占约一半。
  const double slots =
      std::max(1., std::floor((config.max_keyframes - 2.) / 2.) - 2.);
  return uint64_t(std::ceil(
      std::max(config.keyframe_interval_s, config.window_duration_s / slots) *
      1e9));
}
}  // namespace
MotionInitializer::MotionInitializer(const LocalizationConfig& config,
                                     const ImuHistory& imus, MapWorker* map)
    : config_(config),
      imus_(imus),
      lever_arm_(config.gnss_to_imu.translation()),
      node_interval_ns_(NodeInterval(config.lio)),
      window_duration_ns_(uint64_t(config.lio.window_duration_s * 1e9)),
      map_(map) {}

bool MotionInitializer::Start(StaticInitializationSeed seed, uint64_t onset) {
  if (!map_) return false;
  NoiseCovariance noise = NoiseCovariance::Zero();
  const double sigmas[] = {
      std::max(config_.imu_noise.gyro, config_.lio.gyro_noise_floor),
      std::max(config_.imu_noise.accel, config_.lio.accel_noise_floor),
      std::max(config_.imu_noise.gyro_bias, config_.lio.gyro_walk_floor),
      std::max(config_.imu_noise.accel_bias, config_.lio.accel_walk_floor)};
  for (int k = 0; k < 4; ++k)
    noise.block<3, 3>(3 * k, 3 * k)
        .diagonal()
        .setConstant(sigmas[k] * sigmas[k]);
  noise.diagonal().segment<3>(StateLayout::GyroNoise) =
      seed.gyro_noise_density_squared.cwiseMax(sigmas[0] * sigmas[0]);
  noise.diagonal().segment<3>(StateLayout::AccelNoise) =
      seed.accel_noise_density_squared.cwiseMax(sigmas[1] * sigmas[1]);
  noise(StateLayout::WheelScaleNoise, StateLayout::WheelScaleNoise) =
      config_.wheel_speed_scale_walk * config_.wheel_speed_scale_walk;
  static_state_ = seed.state;
  latest_imu_ = seed.state.imu_;
  window_.process_noise = noise;
  motion_begin_ = std::max(onset, seed.state.timestamp_);
  static_end_ = seed.state.timestamp_;
  origin_anchor_ = std::move(seed.origin_anchor);
  window_.gravity = seed.state.gravity_;
  for (const auto& [status, estimate] : seed.gnss_statistics)
    gnss_static_std_.emplace(status, estimate.std_enu_m);
  window_.lidar_static_position_std = seed.lidar_position_std;
  window_.lidar_static_rotation_std = seed.lidar_rotation_std;
  static_priors_.push_back(std::move(seed.imu_prior));
  AddFrame(seed.state);
  LOG(INFO) << "运动初始化开始: timestamp_ns=" << motion_begin_
            << " collect_s=" << config_.lio.window_duration_s
            << " sensor_node_interval_s=" << node_interval_ns_ * 1e-9;
  return true;
}
void MotionInitializer::Reset() {
  window_ = {};
  latest_imu_.reset();
  gnss_seeds_.clear();
  replay_observations_.clear();
  gnss_static_std_.clear();
  static_priors_.clear();
  origin_anchor_.reset();
  motion_begin_ = static_end_ = last_frame_ = attempted_at_ = last_gnss_node_ = 0;
  first_good_ = last_good_ = heading_begin_ = good_fixes_ = 0;
}
std::optional<SensorState> MotionInitializer::State() const {
  return latest_imu_ ? StateAt(latest_imu_->meas_ts_ns) : std::nullopt;
}
bool MotionInitializer::AddImu(const Imu& imu) {
  if (!latest_imu_ || imu.meas_ts_ns <= latest_imu_->meas_ts_ns ||
      imu.meas_ts_ns - latest_imu_->meas_ts_ns > Filter::kMaxImuGapNs)
    return false;
  AdvanceStaticPrior(*latest_imu_, imu);
  latest_imu_ = imu;
  if (static_priors_.size() > kMotionImuCapacity)
    static_priors_.erase(static_priors_.begin(),
                         static_priors_.begin() + kMotionImuTrimBatch);
  return true;
}
std::optional<SensorState> MotionInitializer::StateAt(uint64_t time) const {
  if (!latest_imu_ || time > latest_imu_->meas_ts_ns) return {};
  const auto imu = latest_imu_->meas_ts_ns == time ? latest_imu_ : imus_.At(time);
  const auto prior = StaticPriorAt(time);
  if (!imu || !prior) return {};
  auto state = static_state_;
  state.timestamp_ = time;
  state.imu_ = *imu;
  auto& nominal = state.nominal_state_;
  Eigen::Quaterniond rotation = prior->rotation;
  if (window_.heading) {
    const auto heading_prior = StaticPriorAt(window_.heading->timestamp);
    if (heading_prior) {
      const Eigen::Vector3d forward =
          heading_prior->rotation * config_.wheel_speed_axis;
      const double yaw = window_.heading->yaw - std::atan2(forward.y(), forward.x());
      rotation = RotationExp({0, 0, yaw}) * rotation;
    }
  }
  nominal.set_q(rotation);
  if (time == static_end_) {
    const auto& initial = static_state_.nominal_state_;
    nominal.set_p(initial.p() + initial.q() * lever_arm_ - rotation * lever_arm_);
    return state;
  }
  if (gnss_seeds_.empty()) return state;

  auto right = std::lower_bound(gnss_seeds_.begin(), gnss_seeds_.end(), time,
      [](const GnssSeed& fix, uint64_t t) { return fix.timestamp < t; });
  if (right == gnss_seeds_.end()) --right;
  if (right == gnss_seeds_.begin() && gnss_seeds_.size() > 1) ++right;
  const auto left = right == gnss_seeds_.begin() ? right : std::prev(right);
  Eigen::Vector3d velocity = right->antenna_velocity.value_or(
      Eigen::Vector3d::Zero());
  Eigen::Vector3d position = right->antenna_position;
  if (left != right) {
    const double dt = (right->timestamp - left->timestamp) * 1e-9;
    const Eigen::Vector3d difference =
        (right->antenna_position - left->antenna_position) / dt;
    const double offset = (int64_t(time) - int64_t(left->timestamp)) * 1e-9;
    const double alpha = std::clamp(offset / dt, 0., 1.);
    velocity = (1 - alpha) * left->antenna_velocity.value_or(difference) +
               alpha * right->antenna_velocity.value_or(difference);
    position = (1 - alpha) * left->antenna_position +
               alpha * right->antenna_position + (offset - alpha * dt) * velocity;
  } else {
    position += (int64_t(time) - int64_t(right->timestamp)) * 1e-9 * velocity;
  }
  nominal.set_p(position - rotation * lever_arm_);
  nominal.set_v(velocity - rotation * (imu->gyr - nominal.bg()).cross(lever_arm_));
  return state;
}

void MotionInitializer::AddObservation(Observation observation) {
  if (!active() || observation.timestamp_ <= static_end_) return;
  const auto time = observation.timestamp_;
  if (observation.type_ == ObservationType::kGnss && observation.gnss_fix_) {
    UseGnss(observation);
  }
  if (observation.type_ == ObservationType::kLidar) {
    if (!observation.lidar_ || !observation.lidar_->frame) return;
    UseLidarFrame(*observation.lidar_->frame);
  }
  replay_observations_.emplace(time, std::move(observation));
}

void MotionInitializer::UseLidarFrame(const LidarFrame& frame) {
  const auto time = frame.timestamp;
  if (last_frame_ && (time <= last_frame_ || time - last_frame_ < node_interval_ns_))
    return;
  const auto state = StateAt(time);
  if (!state) return;
  AddFrame(*state, frame);
  last_frame_ = time;
}

void MotionInitializer::UseGnss(const Observation& input) {
  const auto& g = *input.gnss_fix_;
  const auto& limits = config_.gnss_initialization;
  if (g.measurement_time <= static_end_ ||
      (last_good_ && g.measurement_time <= last_good_))
    return;
  if (!IsInitializationFix(g, limits)) {
    good_fixes_ = 0;
    first_good_ = last_good_ = heading_begin_ = 0;
    return;
  }
  if (!origin_anchor_) origin_anchor_ = g;
  auto state = StateAt(g.measurement_time);
  if (!state) {
    LOG_EVERY_T(INFO, 5.0)
        << "联合初始化等待 GNSS 同刻 ENU 初值：gnss_ns=" << g.measurement_time
        << " imu_ns=" << latest_imu_->meas_ts_ns;
    return;
  }
  // 初始化仅以位置质量和时间连续性累积候选；航向由合格运动段提供种子。
  if (last_good_ &&
      g.measurement_time - last_good_ > limits.max_gnss_gap_ns) {
    good_fixes_ = 0;
    first_good_ = 0;
  }
  if (!first_good_) first_good_ = g.measurement_time;
  last_good_ = g.measurement_time;
  ++good_fixes_;
  // 发布同刻状态、ENU 天线位置及噪声，图优化直接使用已构造的观测。
  if (last_gnss_node_ &&
      (g.measurement_time <= last_gnss_node_ ||
       g.measurement_time - last_gnss_node_ < node_interval_ns_))
    return;
  if (input.measurement_.size() != 3 || input.noise_covariance_.rows() != 3)
    return;
  Eigen::Vector3d sigma = input.noise_covariance_.diagonal().cwiseSqrt();
  if (const auto it = gnss_static_std_.find(g.status);
      it != gnss_static_std_.end() && it->second.allFinite())
    sigma = sigma.cwiseMax(it->second);
  const InitializationGnssObservation observation{
      input.measurement_, sigma, g.position_std_dev};
  AddFrame(*state, std::nullopt, observation);
  auto& gnss_seed = gnss_seeds_.emplace_back(
      GnssSeed{g.measurement_time, observation.position, std::nullopt});
  const auto& std_dev = g.linear_velocity_std_dev;
  if (g.linear_velocity.allFinite() &&
      !(std_dev.array() < 0).any() &&
      !(std_dev.array() > limits.max_velocity_std.array()).any())
    gnss_seed.antenna_velocity = g.linear_velocity;
  last_gnss_node_ = g.measurement_time;
  const auto candidate = MotionSeed(g, observation, *state);
  if (window_.heading) {
    if (candidate) window_.heading = *candidate;
    return;
  }
  if (!candidate) {
    heading_begin_ = 0;
    return;
  }
  const Eigen::Vector3d direction =
      state->nominal_state_.q() * config_.wheel_speed_axis;
  const double delta = candidate->yaw - std::atan2(direction.y(), direction.x());
  if (!heading_begin_ || std::abs(std::remainder(delta - heading_delta_,
                                                2 * std::acos(-1.))) >
                             std::max(.05, 3 * candidate->std)) {
    heading_begin_ = candidate->timestamp;
    heading_delta_ = delta;
  }
  if (candidate->timestamp - heading_begin_ < limits.heading_duration_ns)
    return;
  window_.heading = *candidate;
  LOG(INFO) << "ENU 运动航向种子: time=" << candidate->timestamp
            << " yaw_deg=" << candidate->yaw * 180 / std::acos(-1.)
            << " sigma_deg=" << candidate->std * 180 / std::acos(-1.)
            << " source=" << (candidate->from_position_difference
                                  ? "position_difference"
                                  : "GPSFix_velocity");
}

void MotionInitializer::AddFrame(
    SensorState state, std::optional<LidarFrame> cloud,
    std::optional<InitializationGnssObservation> gnss) {
  auto& f = window_.frames;
  auto pos = std::lower_bound(
      f.begin(), f.end(), state.timestamp_,
      [](const auto& f, uint64_t t) { return f.state.timestamp_ < t; });
  if (pos != f.end() && pos->state.timestamp_ == state.timestamp_) {
    if (cloud) pos->lidar = std::move(cloud);
    if (gnss) pos->gnss = std::move(gnss);
    pos->state = state;
  } else
    f.insert(pos, InitializationFrame{state, std::move(cloud), std::move(gnss)});
}
void MotionInitializer::AdvanceStaticPrior(const Imu& previous, const Imu& imu) {
  if (static_priors_.empty()) return;
  auto prior = static_priors_.back();
  const double dt = (imu.meas_ts_ns - prior.timestamp) * 1e-9;
  const Eigen::Vector3d angle = (.5 * (previous.gyr + imu.gyr) - prior.bg) * dt;
  Eigen::Matrix<double, 9, 9> transition =
      Eigen::Matrix<double, 9, 9>::Identity();
  transition.topLeftCorner<3, 3>() = RotationExp(-angle).toRotationMatrix();
  transition.block<3, 3>(0, 3) = -RotationRightJacobian(angle) * dt;
  prior.covariance =
      (transition * prior.covariance * transition.transpose()).eval();
  const double densities[] = {
      std::max(config_.imu_noise.gyro, config_.lio.gyro_noise_floor),
      std::max(config_.imu_noise.gyro_bias, config_.lio.gyro_walk_floor),
      std::max(config_.imu_noise.accel_bias, config_.lio.accel_walk_floor)};
  for (int i = 0; i < 3; ++i)
    prior.covariance.block<3, 3>(3 * i, 3 * i).diagonal().array() +=
        densities[i] * densities[i] * dt;
  prior.rotation = (prior.rotation * RotationExp(angle)).normalized();
  prior.timestamp = imu.meas_ts_ns;
  static_priors_.push_back(prior);
}
std::optional<InitializationWindow::StaticImuPrior>
MotionInitializer::StaticPriorAt(uint64_t time) const {
  auto right = std::lower_bound(
      static_priors_.begin(), static_priors_.end(), time,
      [](const auto& prior, uint64_t t) { return prior.timestamp < t; });
  if (right == static_priors_.end()) return {};
  if (right->timestamp == time) return *right;
  if (right == static_priors_.begin()) return {};
  const auto& left = *std::prev(right);
  const double alpha =
      double(time - left.timestamp) / (right->timestamp - left.timestamp);
  auto result = left;
  result.timestamp = time;
  result.rotation = left.rotation.slerp(alpha, right->rotation);
  result.covariance = (1 - alpha) * left.covariance + alpha * right->covariance;
  return result;
}
std::optional<InitializationWindow> MotionInitializer::PrepareWindow(bool align_inputs) {
  if (!active()) return {};
  const auto ready = latest_imu_->meas_ts_ns;
  // 无在途窗口时，下一次求解的末端已覆盖这些旧观测。
  replay_observations_.erase(replay_observations_.begin(),
                              replay_observations_.upper_bound(ready));
  const auto elapsed = ready >= motion_begin_ ? ready - motion_begin_ : 0;
  auto& frames = window_.frames;
  // 差分航向可读取更早的 GNSS 位置，求解器只接收时间窗内的节点。
  const auto oldest = imus_.Oldest();
  if (!oldest || static_priors_.empty()) return {};
  const auto imu_begin = std::max(*oldest, static_priors_.front().timestamp);
  const auto window_begin = ready - std::min(ready, window_duration_ns_);
  const auto retained_duration =
      std::max(window_duration_ns_, kHeadingDifferenceHistoryNs);
  const auto retained_begin = ready - std::min(ready, retained_duration);
  while (gnss_seeds_.size() > 2 && gnss_seeds_[1].timestamp < retained_begin)
    gnss_seeds_.pop_front();
  const auto by_time = [](const InitializationFrame& frame, uint64_t time) {
    return frame.state.timestamp_ < time;
  };
  const bool add_end = !frames.empty() && frames.back().state.timestamp_ < ready;
  const size_t node_limit = config_.lio.max_keyframes - size_t(add_end);
  auto retained = std::lower_bound(frames.begin(), frames.end(),
                                   std::max(imu_begin, retained_begin), by_time);
  if (frames.size() > config_.lio.max_keyframes)
    retained = std::max(retained, frames.end() - config_.lio.max_keyframes);
  frames.erase(frames.begin(), retained);
  for (auto& frame : frames)
    if (frame.lidar && frame.lidar->scan_begin < *oldest) frame.lidar.reset();
  auto first = std::lower_bound(frames.begin(), frames.end(), window_begin,
                                by_time);
  if (frames.size() > node_limit)
    first = std::max(first, frames.end() - node_limit);
  const auto first_node_time =
      first == frames.end() ? ready : first->state.timestamp_;
  const auto lidar_frames = std::count_if(first, frames.end(),
      [](const InitializationFrame& frame) { return bool(frame.lidar); });
  const auto gnss_frames = std::count_if(first, frames.end(),
      [](const InitializationFrame& frame) { return bool(frame.gnss); });
  if (elapsed < window_duration_ns_ || lidar_frames < 2 ||
      size_t(gnss_frames) < config_.gnss_initialization.min_good_samples ||
      !origin_anchor_ || !window_.heading ||
      window_.heading->timestamp < first_node_time ||
      good_fixes_ < config_.gnss_initialization.min_good_samples ||
      last_good_ - first_good_ <
          config_.gnss_initialization.min_good_duration_ns ||
      last_frame_ <= attempted_at_) {
    LOG_EVERY_T(INFO, 5) << "联合初始化收集: motion_s=" << elapsed * 1e-9 << "/"
                         << config_.lio.window_duration_s
                         << " heading=" << bool(window_.heading)
                         << " nodes=" << std::distance(first, frames.end());
    return {};
  }
  attempted_at_ = last_frame_;
  auto window = window_;
  window.frames.erase(window.frames.begin(),
                      window.frames.begin() + std::distance(frames.begin(), first));
  window.starts_static = first_node_time == static_end_;
  window.static_imu_prior = StaticPriorAt(first_node_time);
  if (!window.static_imu_prior) return {};
  for (auto& frame : window.frames) {
    const auto state = StateAt(frame.state.timestamp_);
    if (!state) return {};
    frame.state = *state;
  }
  if (align_inputs) {
    uint64_t begin = first_node_time;
    for (const auto& frame : window.frames)
      if (frame.lidar) begin = std::min(begin, frame.lidar->scan_begin);
    window.imus = imus_.Between(begin, ready);
  }
  if (add_end) {
    const auto end = State();
    if (!end) return {};
    window.frames.push_back({*end, std::nullopt, std::nullopt});
  }
  return window;
}

std::optional<HeadingSeed> MotionInitializer::MotionSeed(
    const Gnss& g, const InitializationGnssObservation& position,
    const SensorState& state) const {
  const auto& c = config_.gnss_initialization;
  const Eigen::Vector3d omega = state.imu_.gyr - state.nominal_state_.bg();
  if (omega.norm() > c.max_angular_speed) return {};
  Eigen::Vector3d v = g.linear_velocity;
  Eigen::Vector3d sigma = c.velocity_std;
  for (int j = 0; j < 3; ++j) {
    if (!std::isnan(g.linear_velocity_std_dev[j]))
      sigma[j] = g.linear_velocity_std_dev[j];
    if (!std::isfinite(sigma[j]) || sigma[j] < 0 ||
        sigma[j] > c.max_velocity_std[j])
      return {};
  }
  bool difference = false;
  uint64_t time = g.measurement_time;
  if (!v.allFinite()) {
    // 差分方向对应区间中点；只在整个区间转动很小时作为备用种子。
    for (const auto& frame : window_.frames) {
      const auto old_time = frame.state.timestamp_;
      if (!frame.gnss || old_time >= g.measurement_time ||
          g.measurement_time - old_time > kHeadingDifferenceHistoryNs)
        continue;
      const auto& old = *frame.gnss;
      const auto& a = old.position;
      const auto& b = position.position;
      const double dt = (g.measurement_time - old_time) * 1e-9;
      Eigen::Vector3d position_sigma;
      for (int j = 0; j < 3; ++j)
        position_sigma[j] = std::hypot(
            std::isfinite(old.reported_sigma[j]) ? old.reported_sigma[j]
                                                 : c.position_std[j],
            std::isfinite(position.reported_sigma[j]) ? position.reported_sigma[j]
                                                       : c.position_std[j]);
      if ((b - a).head<2>().norm() <
          std::max(3., 5 * position_sigma.head<2>().norm()))
        continue;
      bool straight = true;
      for (const auto& imu : imus_.Between(old_time, g.measurement_time))
        if (imu.meas_ts_ns >= old_time &&
            imu.meas_ts_ns <= g.measurement_time &&
            (imu.gyr - state.nominal_state_.bg()).norm() > c.max_angular_speed)
          straight = false;
      if (!straight) continue;
      v = (b - a) / dt;
      sigma = position_sigma / dt;
      // 把区间中点方向用 IMU 相对旋转输送至当前时刻。
      const uint64_t middle = old_time +
                              (g.measurement_time - old_time) / 2;
      auto mid = StateAt(middle);
      if (!mid) continue;
      const auto forward_mid =
          mid->nominal_state_.q() * config_.wheel_speed_axis;
      const auto forward_now =
          state.nominal_state_.q() * config_.wheel_speed_axis;
      const double dyaw = std::atan2(forward_now.y(), forward_now.x()) -
                          std::atan2(forward_mid.y(), forward_mid.x());
      v = RotationExp({0, 0, dyaw}) * v;
      difference = true;
      break;
    }
  }
  const double speed = v.head<2>().norm();
  if (!v.allFinite() || !std::isfinite(speed) || speed < c.min_speed) return {};
  const Eigen::Vector2d jac(-v.y() / (speed * speed), v.x() / (speed * speed));
  const double yaw_std =
      std::max(.0174532925199433, jac.cwiseProduct(sigma.head<2>()).norm());
  if (yaw_std > c.max_heading_std) return {};
  // 种子只用于初值与检查，不作为独立的航向因子重复叠加。
  return HeadingSeed{time, std::atan2(v.y(), v.x()), yaw_std, v, difference};
}
bool MotionInitializer::CommitOptimization(
    InitializationResult& result,
    const std::vector<std::shared_ptr<const PointCloud>>& pending_lidar) const {
  const auto oldest_imu = imus_.Oldest();
  if (!latest_imu_ || !oldest_imu || !result.process_noise || result.frames.empty() ||
      result.state.timestamp_ > latest_imu_->meas_ts_ns ||
      result.state.timestamp_ < *oldest_imu)
    return false;

  const auto graph_end = result.state.timestamp_;
  const auto replay_end = latest_imu_->meas_ts_ns;
  Filter candidate;
  if (!candidate.SetNoiseCovariance(*result.process_noise) ||
      !candidate.SetInitialState(result.state, graph_end))
    return false;

  LidarProcessor replay_map(config_);
  std::vector<MapKeyframe> keyframes;
  std::vector<SensorState> graph_states;
  for (auto& frame : result.frames) {
    graph_states.push_back(frame.state);
    if (!frame.lidar) continue;
    replay_map.Insert(*frame.lidar, frame.state.nominal_state_);
    keyframes.push_back({std::make_shared<const LidarFrame>(*frame.lidar),
                         StatePose(frame.state.nominal_state_)});
  }
  size_t replayed = 0, lidar_inputs = 0, rematched = 0, recovered = 0;
  uint64_t last_gnss = 0;
  std::multimap<uint64_t, Observation> replay(
      replay_observations_.upper_bound(graph_end), replay_observations_.end());
  for (const auto& cloud : pending_lidar) {
    const auto time = cloud->meas_ts_ns;
    const auto [begin, end] = replay.equal_range(time);
    if (std::any_of(begin, end, [](const auto& event) {
          return bool(event.second.lidar_);
        }))
      continue;
    LidarFrame frame;
    frame.timestamp = time;
    frame.raw = cloud;
    Observation observation;
    observation.timestamp_ = time;
    observation.type_ = ObservationType::kLidar;
    observation.lidar_ = std::make_shared<const LidarObservationData>(
        LidarObservationData{std::make_shared<const LidarFrame>(std::move(frame))});
    replay.emplace(time, std::move(observation));
  }
  auto event = replay.begin();
  for (const auto& imu : imus_.After(graph_end)) {
    if (imu.meas_ts_ns > replay_end) break;
    if (!candidate.Predict(imu)) return false;
    while (event != replay.end() && event->first <= imu.meas_ts_ns) {
      auto observation = event->second;
      const auto time = event++->first;
      if (observation.lidar_) {
        ++lidar_inputs;
        auto prediction = candidate.StateAt(time);
        if (!prediction) return false;
        auto frame = replay_map.Prepare(observation.lidar_->frame->raw,
                                       imus_.Around(time, 256), *prediction);
        if (!frame) continue;
        if (frame->structural_gravity) {
          const auto outcome = candidate.Update(StructuralGravity::MakeObservation(
              time, *frame->structural_gravity));
          if (outcome == ObservationUpdateResult::kPredictionFailed) return false;
          prediction = candidate.StateAt(time);
          if (!prediction) return false;
        }
        const bool has_map = !replay_map.Empty();
        if (has_map) {
          auto rematch = replay_map.MakeObservation(
              *frame, prediction->nominal_state_, nullptr,
              window_.lidar_static_position_std, window_.lidar_static_rotation_std);
          const auto outcome = candidate.Update(std::move(rematch));
          if (outcome == ObservationUpdateResult::kPredictionFailed) return false;
          if (outcome == ObservationUpdateResult::kAccepted) {
            ++rematched;
          } else {
            // 图求解期间可能驶出优化后的地图覆盖范围。在可信 GNSS
            // 后验处补一个关键帧，使后续扫描能在新位置继续匹配。
            const bool gnss_recent = last_gnss && time >= last_gnss &&
                time - last_gnss <= config_.gnss_initialization.max_gnss_gap_ns;
            const auto& last_pose = keyframes.back().pose;
            const double separation =
                (prediction->nominal_state_.p() - last_pose.translation()).norm();
            if (!gnss_recent ||
                separation < 2 * config_.lio.correspondence_distance_m)
              continue;
            ++recovered;
          }
        }
        const auto state = candidate.StateAt(time);
        if (!state) return false;
        replay_map.Insert(*frame, state->nominal_state_);
        keyframes.push_back({std::make_shared<const LidarFrame>(std::move(*frame)),
                             StatePose(state->nominal_state_)});
      } else {
        const auto type = observation.type_;
        const auto outcome = candidate.Update(std::move(observation));
        if (outcome == ObservationUpdateResult::kPredictionFailed)
          return false;
        if (type == ObservationType::kGnss &&
            outcome == ObservationUpdateResult::kAccepted)
          last_gnss = time;
        ++replayed;
      }
    }
  }
  if (candidate.state().timestamp_ != replay_end) return false;
  graph_states.back() = result.state;
  candidate.MergeOptimizedHistory(
      graph_states, imus_.Between(graph_states.front().timestamp_, graph_end));
  result.state = candidate.state();
  result.observation_start = graph_end;
  result.replayed_filter = std::move(candidate);
  result.map_generation = map_->Begin(true, std::move(keyframes));
  map_->Flush();
  if (!map_->View(result.map_generation)) return false;
  LOG(INFO) << "初始化历史回放: graph_end_ns=" << graph_end
            << " replay_end_ns=" << replay_end << " observations=" << replayed
            << " lidar_inputs=" << lidar_inputs << " lidar_rematched=" << rematched
            << " lidar_gnss_seeds=" << recovered;
  return true;
}

}  // namespace SLAM::Localization
