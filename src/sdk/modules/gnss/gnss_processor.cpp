#include "modules/gnss/gnss_processor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "common/transform/coordinate.hpp"
#include "modules/imu/preintegration.hpp"
#include "modules/imu/stationary_detector.hpp"

namespace SLAM::Localization {
namespace {
const Eigen::Vector3d& NoiseFloor(GnssStatus status,
                                  const GnssPositionConfig& config) {
  switch (status) {
    case GnssStatus::PSRDIFF:
    case GnssStatus::PPP:
      return config.differential_std_floor;
    case GnssStatus::RTK_FLOAT:
      return config.float_std_floor;
    case GnssStatus::RTK_INTEGER:
    case GnssStatus::GOOD:
      return config.fixed_std_floor;
    default:
      return config.single_std_floor;
  }
}
}  // namespace

bool GnssPositionConfig::IsValid() const {
  for (int i = 0; i < 3; ++i)
    if (!std::isfinite(std_scale[i]) || std_scale[i] <= 0 ||
        std_scale[i] > 100 || !std::isfinite(prior_position_std_floor[i]) ||
        prior_position_std_floor[i] < 0 || prior_position_std_floor[i] > 10)
      return false;
  for (const auto& floor : {single_std_floor, differential_std_floor,
                            float_std_floor, fixed_std_floor})
    for (double value : floor)
      if (!std::isfinite(value) || value <= 0 ||
          !std::isfinite(value * value) || value * value <= 0)
        return false;
  return std::isfinite(innovation_gate) && innovation_gate > 0 &&
         std::isfinite(innovation_gate * innovation_gate) &&
         innovation_gate * innovation_gate > 0;
}

GnssProcessor::GnssProcessor(const GnssPositionConfig& config,
                             const Eigen::Vector3d& lever_arm)
    : config_(config), lever_arm_(lever_arm) {
  if (!config_.IsValid() || !lever_arm_.allFinite())
    throw std::invalid_argument("Invalid GNSS processor configuration");
}

std::optional<Eigen::Vector3d> GnssProcessor::PositionStd(
    const Gnss& gnss) const {
  Eigen::Vector3d sigma = NoiseFloor(gnss.status, config_);
  for (int i = 0; i < 3; ++i) {
    const double reported = gnss.position_std_dev[i];
    if (std::isnan(reported)) continue;
    if (!std::isfinite(reported) || reported < 0 ||
        !std::isfinite(reported * reported))
      return std::nullopt;
    sigma[i] = std::max(sigma[i], reported);
  }
  sigma = sigma.cwiseProduct(config_.std_scale);
  if (!sigma.allFinite() || !sigma.array().square().isFinite().all() ||
      (sigma.array().square() <= 0).any())
    return std::nullopt;
  return sigma;
}
std::optional<Observation> GnssProcessor::Process(const Gnss& gnss,
                                                  bool initializing) const {
  if ((!config_.enabled && !initializing) || !gnss.HasValidPosition())
    return std::nullopt;
  const auto standard_deviation = PositionStd(gnss);
  if (!standard_deviation) return std::nullopt;
  const Eigen::Vector3d sigma = *standard_deviation;
  Eigen::Vector3d position;
  if (!CoordinateTrans::GetInstance()->ProjectPosition(
          gnss.position, gnss.height_is_ellipsoidal, &position))
    return std::nullopt;
  Observation observation;
  observation.timestamp_ = gnss.measurement_time;
  observation.type_ = ObservationType::kGnss;
  observation.gnss_fix_ = std::make_shared<const Gnss>(gnss);
  observation.measurement_ = position;
  observation.noise_covariance_ = sigma.array().square().matrix().asDiagonal();
  observation.max_nis_ = config_.innovation_gate * config_.innovation_gate;
  observation.prior_position_std_floor_ = config_.prior_position_std_floor;
  const Eigen::Vector3d lever = lever_arm_;
  Eigen::Matrix3d lever_skew;
  lever_skew << 0, -lever.z(), lever.y(), lever.z(), 0, -lever.x(), -lever.y(),
      lever.x(), 0;
  observation.linearize_ =
      [lever, lever_skew](const NominalState& state,
                          const Eigen::VectorXd& measurement,
                          Eigen::VectorXd& residual, ObservationMatrix& h) {
        if (measurement.size() != 3) return false;
        const Eigen::Matrix3d rotation = state.q().toRotationMatrix();
        residual = measurement - (state.p() + rotation * lever);
        h = ObservationMatrix::Zero(3, StateLayout::ErrorStateDim);
        h.block<3, 3>(0, StateLayout::ErrorPosition).setIdentity();
        // Right attitude error: R Exp(dtheta) l = R l - R [l]x dtheta.
        h.block<3, 3>(0, StateLayout::ErrorRotation) = -rotation * lever_skew;
        return true;
      };
  if (!observation.IsMeasurementValid()) return std::nullopt;
  return observation;
}

bool GnssProcessor::IsInitializationFix(const Gnss& fix) const {
  const auto& c = initialization_config_;
  if (!fix.HasValidPosition() || fix.num_sats < c.min_satellites ||
      std::find(c.allowed_statuses.begin(), c.allowed_statuses.end(),
                fix.status) == c.allowed_statuses.end())
    return false;
  for (int i = 0; i < 3; ++i) {
    const double s = std::isnan(fix.position_std_dev[i])
                         ? c.position_std[i]
                         : fix.position_std_dev[i];
    if (!std::isfinite(s) || s < 0 || s > c.max_position_std[i]) return false;
  }
  return true;
}

namespace {
bool SetInitializationOrigin(const Gnss& fix) {
  auto* coordinates = CoordinateTrans::GetInstance();
  if (!coordinates->HasOrigin() &&
      !coordinates->SetOrigin(fix.position, fix.height_is_ellipsoidal,
                              fix.measurement_time))
    return false;
  Eigen::Vector3d p;
  return coordinates->ProjectPosition(fix.position, fix.height_is_ellipsoidal,
                                      &p);
}
}  // namespace

GnssProcessor::GnssProcessor(const LocalizationConfig& config,
                             TimeBuffer<Observation, std::multimap>& observations,
                             const TimeBuffer<Imu, std::deque>* imus)
    : GnssProcessor(config.gnss_position, config.gnss_to_imu.translation()) {
  initialization_config_ = config.gnss_initialization;
  observations_ = &observations;
  if (config.lio.enable_initialization_optimization) imus_ = imus;
}

std::optional<Observation> GnssProcessor::MakeVelocityObservation(
    const Gnss& fix) const {
  if (!fix.linear_velocity.allFinite()) return {};
  const auto [before, at_or_after] = imus_->Bracket(fix.measurement_time);
  if (!at_or_after) return {};
  const auto imu = InterpolateImu(before ? *before : *at_or_after,
                                  *at_or_after, fix.measurement_time);
  if (!imu) return {};
  Eigen::Vector3d sigma = initialization_config_.velocity_std;
  for (int i = 0; i < 3; ++i) {
    const auto reported = fix.linear_velocity_std_dev[i];
    if (std::isfinite(reported) && reported > 0)
      sigma[i] = std::max(sigma[i], reported);
    if (std::isfinite(fix.speed_accuracy) && fix.speed_accuracy > 0)
      sigma[i] = std::max(sigma[i], fix.speed_accuracy);
  }
  if ((sigma.array() > initialization_config_.max_velocity_std.array()).any())
    return {};
  Observation observation;
  observation.timestamp_ = fix.measurement_time;
  observation.type_ = ObservationType::kGnssVelocity;
  observation.measurement_ = fix.linear_velocity;
  observation.noise_covariance_ = sigma.array().square().matrix().asDiagonal();
  observation.max_nis_ = config_.innovation_gate * config_.innovation_gate;
  observation.linearize_ = [lever = lever_arm_, gyro = imu->gyr](
      const NominalState& state, const Eigen::VectorXd& measurement,
      Eigen::VectorXd& residual, ObservationMatrix& h) {
    if (measurement.size() != 3) return false;
    const Eigen::Matrix3d rotation = state.q().toRotationMatrix();
    const Eigen::Vector3d relative = (gyro - state.bg()).cross(lever);
    const auto skew = [](const Eigen::Vector3d& v) {
      Eigen::Matrix3d matrix;
      matrix << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
      return matrix;
    };
    residual = measurement - (state.v() + rotation * relative);
    h = ObservationMatrix::Zero(3, StateLayout::ErrorStateDim);
    h.block<3, 3>(0, StateLayout::ErrorVelocity).setIdentity();
    h.block<3, 3>(0, StateLayout::ErrorRotation) = -rotation * skew(relative);
    h.block<3, 3>(0, StateLayout::ErrorGyroBias) = rotation * skew(lever);
    return true;
  };
  return observation;
}

bool GnssProcessor::SetGnss(const Gnss& gnss, std::optional<uint64_t> imu_ready) {
  if (gnss.measurement_time > uint64_t(INT64_MAX) || !observations_) return false;
  std::lock_guard<std::mutex> lock(mutex_);
  inputs_.push_back(gnss);
  if (inputs_.size() > 1000) inputs_.pop_front();
  if (imu_ready) AdvanceLocked(*imu_ready);
  return true;
}
void GnssProcessor::Advance(std::optional<uint64_t> imu_ready) {
  if (!imu_ready || !observations_) return;
  std::lock_guard<std::mutex> lock(mutex_);
  AdvanceLocked(*imu_ready);
}
void GnssProcessor::AdvanceLocked(uint64_t imu_ready) {
  auto& detector = StationaryDetector::GetInstance();
  if (inputs_.empty() || !detector.Ready()) return;
  while (!inputs_.empty() && inputs_.front().measurement_time <= imu_ready) {
    auto fix = std::move(inputs_.front());
    inputs_.pop_front();
    const auto state = detector.StateAt(fix.measurement_time);
    if (state == MotionState::kUnknown) continue;
    const bool good = IsInitializationFix(fix);
    const auto motion_begin = initializing_ ? detector.FirstMotionTime()
                                            : std::nullopt;
    const bool stationary = state == MotionState::kStationary &&
                            (!motion_begin || fix.measurement_time < *motion_begin);
    if (stationary) {
      if (!stationary_segment_) ResetStaticStatistics();
      stationary_segment_ = true;
      if (good && (!fix.linear_velocity.allFinite() ||
                   fix.linear_velocity.norm() < .3)) {
        AddStaticFix(fix);
      } else {
        origin_candidates_.clear();
      }
    } else if (stationary_segment_) {
      last_static_ = MakeStaticSnapshot();
      stationary_segment_ = false;
    }
    if (initializing_ && !good) continue;
    if (!CoordinateTrans::GetInstance()->HasOrigin() &&
        (stationary || !good || !SetInitializationOrigin(fix)))
      continue;
    if (auto observation = Process(fix, initializing_)) {
      if (const auto it = last_static_.std_by_status.find(fix.status);
          it != last_static_.std_by_status.end()) {
        auto diagonal = observation->noise_covariance_.diagonal();
        diagonal = diagonal.cwiseMax(it->second.array().square().matrix());
      }
      observations_->Push(fix.measurement_time, std::move(*observation));
      if (initializing_ && !stationary && imus_) {
        if (auto velocity = MakeVelocityObservation(fix)) {
          observations_->Push(fix.measurement_time, std::move(*velocity));
        }
      }
    }
  }
}

void GnssProcessor::AddStaticFix(const Gnss& fix) {
  const auto& limits = initialization_config_;
  if (static_origin_) {
    AccumulateStaticPosition(fix);
    return;
  }

  // 保留建立原点所需的连续样本，世界 ENU 就绪后统一计入统计。
  if (!origin_candidates_.empty() &&
      fix.measurement_time - origin_candidates_.back().measurement_time >
          limits.max_gnss_gap_ns)
    origin_candidates_.clear();
  origin_candidates_.push_back(fix);
  if (origin_candidates_.size() < limits.min_good_samples ||
      fix.measurement_time - origin_candidates_.front().measurement_time <
          limits.min_good_duration_ns)
    return;
  if (SetInitializationOrigin(origin_candidates_.front())) {
    static_origin_ = origin_candidates_.front();
    for (const auto& sample : origin_candidates_) AccumulateStaticPosition(sample);
  }
  origin_candidates_.clear();
}

void GnssProcessor::AccumulateStaticPosition(const Gnss& fix) {
  Eigen::Vector3d enu;
  if (!CoordinateTrans::GetInstance()->ProjectPosition(
          fix.position, fix.height_is_ellipsoidal, &enu))
    return;
  static_antenna_.Add(enu);
  auto& stats = static_by_status_[fix.status];
  if (!stats.position.Count()) stats.first = fix.measurement_time;
  stats.last = fix.measurement_time;
  stats.position.Add(enu);
}

StaticGnssSnapshot GnssProcessor::MakeStaticSnapshot() const {
  const auto& limits = initialization_config_;
  StaticGnssSnapshot result;
  result.origin = static_origin_;
  if (static_antenna_.Count() >= limits.min_good_samples) {
    result.antenna_mean_enu = static_antenna_.Mean();
    result.antenna_std_enu = static_antenna_.StandardDeviation();
  }
  for (const auto& [status, stats] : static_by_status_) {
    const Eigen::Vector3d sigma = stats.position.StandardDeviation();
    if (stats.position.Count() >= std::max<size_t>(2, limits.min_good_samples) &&
        stats.last - stats.first >= limits.min_good_duration_ns &&
        sigma.allFinite())
      result.std_by_status.emplace(status, sigma);
  }
  return result;
}

void GnssProcessor::ResetStaticStatistics() {
  static_origin_.reset();
  origin_candidates_.clear();
  static_by_status_.clear();
  static_antenna_ = {};
}

void GnssProcessor::FinishInitialization() {
  std::lock_guard<std::mutex> lock(mutex_);
  initializing_ = false;
}
void GnssProcessor::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  inputs_.clear();
  ResetStaticStatistics();
  last_static_ = {};
  stationary_segment_ = false;
  initializing_ = true;
}
StaticGnssSnapshot GnssProcessor::StaticStatistics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stationary_segment_ ? MakeStaticSnapshot() : last_static_;
}
}  // namespace SLAM::Localization
