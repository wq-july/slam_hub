#include "modules/gnss/gnss_processor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "common/transform/coordinate.hpp"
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
bool IsInitializationFix(const Gnss& fix, const InitializationConfig& c) {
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
void StaticGnssCalibration::Add(const Gnss& fix,
                                const InitializationConfig& limits) {
  if (!IsInitializationFix(fix, limits) ||
      (fix.linear_velocity.allFinite() && fix.linear_velocity.norm() >= .3)) {
    origin_candidate_.reset();
    origin_good_ = 0;
    return;
  }
  if (!origin_candidate_ ||
      fix.measurement_time - origin_last_ > limits.max_gnss_gap_ns) {
    origin_candidate_ = fix;
    origin_good_ = 0;
  }
  origin_last_ = fix.measurement_time;
  ++origin_good_;
  if (!gnss_reference_) gnss_reference_ = fix;
  if (fix.height_is_ellipsoidal != gnss_reference_->height_is_ellipsoidal)
    return;
  Eigen::Vector3d enu;
  if (CoordinateTrans::GetInstance()->ProjectPosition(
          fix.position, fix.height_is_ellipsoidal, &enu))
    antenna_.Add(enu);
  const bool surveyed = limits.static_reference_lla &&
                        fix.height_is_ellipsoidal ==
                            limits.static_reference_height_is_ellipsoidal;
  const auto& reference =
      surveyed ? *limits.static_reference_lla : gnss_reference_->position;
  Eigen::Vector3d offset;
  if (!CoordinateTrans::GetInstance()->ProjectRelativePosition(
          fix.position, reference, fix.height_is_ellipsoidal, &offset))
    return;
  auto& stats = gnss_[fix.status];
  if (!stats.position.count) stats.first = fix.measurement_time;
  stats.last = fix.measurement_time;
  stats.position.Add(offset);
}

void StaticGnssCalibration::FinishOrigin(const InitializationConfig& limits) {
  if (!origin_anchor_ && origin_candidate_ &&
      origin_good_ >= limits.min_good_samples &&
      origin_last_ - origin_candidate_->measurement_time >=
          limits.min_good_duration_ns &&
      SetInitializationOrigin(*origin_candidate_))
    origin_anchor_ = origin_candidate_;
}
StaticGnssSnapshot StaticGnssCalibration::Snapshot(
    const InitializationConfig& limits) const {
  StaticGnssSnapshot result;
  result.origin = origin_anchor_;
  if (antenna_.count >= limits.min_good_samples) {
    result.antenna_mean_enu = antenna_.mean;
    result.antenna_std_enu = antenna_.Variance().cwiseSqrt();
  }
  for (const auto& [status, stats] : gnss_) {
    const Eigen::Vector3d sigma = stats.position.Variance().cwiseSqrt();
    const bool surveyed = limits.static_reference_lla && gnss_reference_ &&
                          gnss_reference_->height_is_ellipsoidal ==
                              limits.static_reference_height_is_ellipsoidal;
    if (stats.position.count >= std::max<size_t>(2, limits.min_good_samples) &&
        stats.last - stats.first >= limits.min_good_duration_ns &&
        sigma.allFinite())
      result.estimates.emplace(status, StaticGnssEstimate{
          stats.position.mean, sigma, stats.position.count, surveyed});
  }
  return result;
}

GnssProcessor::GnssProcessor(const LocalizationConfig& config,
                             TimestampQueue<Observation>& observations,
                             TimestampQueue<Observation>* graph_observations,
                             const ImuHistory* imus)
    : GnssProcessor(config.gnss_position, config.gnss_to_imu.translation()) {
  initialization_config_ = config.gnss_initialization;
  observations_ = &observations;
  graph_observations_ = graph_observations;
  imus_ = imus;
}

std::optional<Observation> GnssProcessor::MakeVelocityObservation(
    const Gnss& fix) const {
  if (!imus_ || !fix.linear_velocity.allFinite() ||
      fix.linear_velocity.head<2>().norm() < .3)
    return {};
  const auto imu = imus_->At(fix.measurement_time);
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
    const bool good = IsInitializationFix(fix, initialization_config_);
    const bool moving = good && fix.linear_velocity.allFinite() &&
                        fix.linear_velocity.head<2>().norm() >= .3;
    if (state == MotionState::kStationary && !moving) {
      motion_since_.reset();
      if (!stationary_segment_) static_calibration_ = {};
      stationary_segment_ = true;
      static_calibration_.Add(fix, initialization_config_);
      static_calibration_.FinishOrigin(initialization_config_);
      continue;
    }
    if (stationary_segment_) {
      last_static_ = static_calibration_.Snapshot(initialization_config_);
      stationary_segment_ = false;
    }
    if (moving) {
      if (!motion_since_ ||
          fix.measurement_time - last_gnss_motion_ >
              initialization_config_.max_gnss_gap_ns)
        motion_since_ = fix.measurement_time;
      last_gnss_motion_ = fix.measurement_time;
    }
    if (initializing_ && !good) continue;
    if (!CoordinateTrans::GetInstance()->HasOrigin() &&
        (!good || !SetInitializationOrigin(fix)))
      continue;
    if (auto observation = Process(fix, initializing_)) {
      if (const auto it = last_static_.estimates.find(fix.status);
          it != last_static_.estimates.end()) {
        auto diagonal = observation->noise_covariance_.diagonal();
        diagonal = diagonal.cwiseMax(it->second.std_enu_m.array().square().matrix());
      }
      if (initializing_ && graph_observations_) {
        Observation graph;
        graph.timestamp_ = fix.measurement_time;
        graph.type_ = ObservationType::kGnss;
        graph.gnss_fix_ = observation->gnss_fix_;
        graph.measurement_ = observation->measurement_;
        graph.noise_covariance_ = observation->noise_covariance_;
        graph_observations_->Push(graph.timestamp_, std::move(graph));
      }
      observations_->Push(fix.measurement_time, std::move(*observation));
      if (initializing_ && good) {
        if (auto velocity = MakeVelocityObservation(fix)) {
          if (graph_observations_) {
            Observation graph;
            graph.timestamp_ = fix.measurement_time;
            graph.type_ = ObservationType::kGnssVelocity;
            graph.measurement_ = velocity->measurement_;
            graph.noise_covariance_ = velocity->noise_covariance_;
            graph_observations_->Push(graph.timestamp_, std::move(graph));
          }
          observations_->Push(fix.measurement_time, std::move(*velocity));
        }
      }
    }
  }
}
void GnssProcessor::FinishInitialization() {
  std::lock_guard<std::mutex> lock(mutex_);
  initializing_ = false;
}
void GnssProcessor::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  inputs_.clear();
  static_calibration_ = {};
  last_static_ = {};
  motion_since_.reset();
  last_gnss_motion_ = 0;
  stationary_segment_ = false;
  initializing_ = true;
}
StaticGnssSnapshot GnssProcessor::StaticStatistics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stationary_segment_ ? static_calibration_.Snapshot(initialization_config_)
                             : last_static_;
}
std::optional<uint64_t> GnssProcessor::MotionSince() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!motion_since_) return {};
  const auto stats = StationaryDetector::GetInstance().Statistics();
  if (!stats || (stats->last.meas_ts_ns > last_gnss_motion_ &&
                 stats->last.meas_ts_ns - last_gnss_motion_ >
                     initialization_config_.max_gnss_gap_ns))
    return {};
  return motion_since_;
}
}  // namespace SLAM::Localization
