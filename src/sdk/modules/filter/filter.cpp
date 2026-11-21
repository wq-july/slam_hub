#include "modules/filter/filter.hpp"

#include <glog/logging.h>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <utility>

#include "modules/imu/preintegration.hpp"

namespace SLAM::Localization {
namespace {
bool ValidCovariance(const Covariance& p) {
  if (!p.allFinite()) return false;
  const double scale = p.cwiseAbs().maxCoeff();
  if (scale == 0) return true;
  const Covariance scaled = p / scale;
  if ((scaled - scaled.transpose()).cwiseAbs().maxCoeff() > 1e-12) return false;
  Eigen::SelfAdjointEigenSolver<Covariance> solver(
      (0.5 * scaled + 0.5 * scaled.transpose()).eval(), Eigen::EigenvaluesOnly);
  return solver.info() == Eigen::Success &&
         solver.eigenvalues().minCoeff() >= -1e-12;
}

Eigen::Matrix3d Skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d s;
  s << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return s;
}
}  // namespace

Filter::Filter(std::size_t imu_history_capacity)
    : imu_history_capacity_(imu_history_capacity) {
  if (imu_history_capacity < 2)
    throw std::invalid_argument("Filter history needs at least two IMU samples");
}

bool Filter::SetNoiseCovariance(const NoiseCovariance& noise) {
  return predictor_.SetNoiseCovariance(noise);
}

bool Filter::SetInitialState(const SensorState& state,
                             uint64_t initialization_time) {
  if (initialization_time < state.timestamp_) return false;
  Predictor initial = predictor_;
  if (!initial.SetState(state)) return false;
  Reset();
  predictor_ = std::move(initial);
  initialization_time_ = initialization_time;
  imus_.push_back(predictor_.state().imu_);
  StoreState();
  return true;
}

bool Filter::Predict(const Imu& imu) {
  if (!has_state() || imu.meas_ts_ns <= state().timestamp_ || !Advance(imu))
    return false;
  imus_.push_back(imu);
  PruneHistory();
  return true;
}

bool Filter::Advance(const Imu& imu) {
  if (imu.meas_ts_ns <= state().timestamp_ ||
      imu.meas_ts_ns - state().timestamp_ > kMaxImuGapNs ||
      !predictor_.Predict(imu))
    return false;
  StoreState();
  return true;
}

bool Filter::PredictTo(uint64_t timestamp) {
  if (timestamp == state().timestamp_) return true;
  if (timestamp < state().timestamp_) return false;
  auto next = std::upper_bound(
      imus_.begin(), imus_.end(), state().timestamp_,
      [](uint64_t time, const Imu& imu) { return time < imu.meas_ts_ns; });
  for (; next != imus_.end() && next->meas_ts_ns <= timestamp; ++next)
    if (!Advance(*next)) return false;
  if (state().timestamp_ == timestamp) return true;
  if (next == imus_.end() ||
      next->meas_ts_ns - state().timestamp_ > kMaxImuGapNs)
    return false;
  const auto& before = state().imu_;
  const double alpha = double(timestamp - before.meas_ts_ns) /
                       double(next->meas_ts_ns - before.meas_ts_ns);
  Imu aligned = before;
  aligned.meas_ts_ns = timestamp;
  aligned.meas_ts_s = timestamp * 1e-9;
  aligned.acc = (1 - alpha) * before.acc + alpha * next->acc;
  aligned.gyr = (1 - alpha) * before.gyr + alpha * next->gyr;
  return Advance(aligned);
}

ObservationUpdateResult Filter::Update(Observation observation,
                                        const Observation** applied) {
  using Result = ObservationUpdateResult;
  if (applied) *applied = nullptr;
  if (!has_state()) return Result::kNotInitialized;
  const uint64_t time = observation.timestamp_;
  if (time <= initialization_time_) return Result::kBeforeInitialization;
  if ((!observation.linearize_ && !observation.information_model_) ||
      !observation.IsMeasurementValid())
    return Result::kInvalidObservation;
  const uint64_t latest = state().timestamp_;
  if (time > latest) return Result::kFuture;
  if (time <= imus_.front().meas_ts_ns) return Result::kOutsideHistory;
  auto after = states_.lower_bound(time);
  if (after == states_.begin()) return Result::kOutsideHistory;
  // Start strictly before this observation. A state at its own timestamp may
  // already contain a correction and must never be used as the update prior.
  const SensorState base = std::prev(after)->second;
  const auto [first, last] = observations_.equal_range(time);
  const double priority = Observation::UpdatePriority(observation);
  const auto position = std::find_if(first, last, [&](const auto& event) {
    return Observation::UpdatePriority(event.second) < priority;
  });
  const auto inserted =
      observations_.emplace_hint(position, time, std::move(observation));

  if (!ReplayFrom(base, latest)) return Result::kPredictionFailed;
  if (applied) *applied = &inserted->second;
  return inserted->second.update_status_ == UpdateStatus::kAccepted
             ? Result::kAccepted
             : Result::kRejected;
}

bool Filter::ReplayFrom(const SensorState& base, uint64_t latest) {
  if (!predictor_.SetState(base)) {
    Reset();
    return false;
  }
  states_.erase(states_.upper_bound(base.timestamp_), states_.end());
  // Iterate the persistent history directly. Earlier observations between the
  // checkpoint and this fix, and all later fixes, are relinearized in order.
  for (auto event = observations_.upper_bound(base.timestamp_);
       event != observations_.end() && event->first <= latest; ++event) {
    if (!PredictTo(event->first)) {
      // An invalid suffix must not be published as a mixture of old/new states.
      // The owner will request GNSS initialization again after this failure.
      Reset();
      return false;
    }
    Correct(event->second);
    StoreState();
  }
  if (!PredictTo(latest)) {
    Reset();
    return false;
  }
  return true;
}

bool Filter::Correct(Observation& raw) {
  raw.update_status_ = UpdateStatus::kNotProcessed;
  raw.nis_ = std::numeric_limits<double>::quiet_NaN();
  try {
    if (raw.information_model_) {
      raw.update_status_ = UpdateStatus::kLinearizationFailed;
      const SensorState prior = state();
      Eigen::LLT<Covariance> factor(prior.covariance_);
      if (factor.info() != Eigen::Success) return false;
      const Covariance precision = factor.solve(Covariance::Identity());
      SensorState candidate = prior;
      Covariance normal;
      // 同一先验反复线性化，绝不把本帧当作多次独立观测融合。
      for (int iteration = 0; iteration <= 6; ++iteration) {
        Observation::Information info;
        if (!raw.information_model_(candidate.nominal_state_, info) ||
            info.rows < 18 || !std::isfinite(info.cost) || info.cost < 0 ||
            !info.matrix.allFinite() || !info.vector.allFinite())
          return false;
        ErrorState::ErrorVector error;
        const auto& a = prior.nominal_state_;
        const auto& b = candidate.nominal_state_;
        const Eigen::Vector3d angle = RotationLog(a.q().conjugate() * b.q());
        error << b.p() - a.p(), b.v() - a.v(), angle, b.bg() - a.bg(),
            b.ba() - a.ba(), b.wheel_scale() - a.wheel_scale();
        Covariance jacobian = Covariance::Identity();
        jacobian.block<3, 3>(6, 6) = RotationRightJacobian(angle).inverse();
        normal = info.matrix + jacobian.transpose() * precision * jacobian;
        Eigen::LDLT<Covariance> solve(normal);
        if (solve.info() != Eigen::Success || !solve.isPositive()) return false;
        if (iteration == 6) {
          candidate.covariance_ = solve.solve(Covariance::Identity());
          candidate.covariance_ = (.5 * candidate.covariance_ +
                                   .5 * candidate.covariance_.transpose())
                                      .eval();
          if (!ValidCovariance(candidate.covariance_) ||
              !predictor_.SetState(candidate))
            return false;
          raw.update_status_ = UpdateStatus::kAccepted;
          // 鲁棒几何代价不是创新协方差下的 NIS，保留未计算标记。
          return true;
        }
        const ErrorState::ErrorVector delta =
            solve.solve(info.vector - jacobian.transpose() * precision * error);
        if (!delta.allFinite() || delta.head<3>().norm() > 2 ||
            delta.segment<3>(6).norm() > .5 ||
            !candidate.nominal_state_.InjectError(ErrorState(delta)))
          return false;
      }
      return false;
    }
    // Keep the persistent measurement/model unchanged. Only the lightweight
    // outcome is copied back; large linearization matrices stay temporary.
    Observation observation = raw;
    SensorState posterior = state();
    // 可信位置观测可显式启用快速修正。P <- D P D，保留全部交叉项。
    Eigen::Matrix<double, StateLayout::ErrorStateDim, 1> scale =
        Eigen::Matrix<double, StateLayout::ErrorStateDim, 1>::Ones();
    for (int axis = 0; axis < 3; ++axis) {
      const double floor = observation.prior_position_std_floor_[axis];
      const double variance = posterior.covariance_(axis, axis);
      if (floor > 0 && variance > 0)
        scale[axis] = std::max(1., floor / std::sqrt(variance));
      else if (floor > 0 && variance <= 0)
        posterior.covariance_(axis, axis) = floor * floor;
    }
    posterior.covariance_ =
        scale.asDiagonal() * posterior.covariance_ * scale.asDiagonal();
    if (!observation.Linearize(posterior)) {
      raw.update_status_ = UpdateStatus::kLinearizationFailed;
      return false;
    }
    const bool accepted = ApplyCorrection(observation, posterior);
    raw.update_status_ = observation.update_status_;
    raw.nis_ = observation.nis_;
    if (!accepted) return false;
    if (!predictor_.SetState(posterior)) {
      raw.update_status_ = UpdateStatus::kInvalidCorrection;
      return false;
    }
    return true;
  } catch (const std::exception& error) {
    raw.update_status_ = UpdateStatus::kLinearizationFailed;
    LOG_EVERY_T(WARNING, 2.0) << "Observation model failed: " << error.what();
    return false;
  }
}

bool Filter::ApplyCorrection(Observation& observation,
                             SensorState& state) const {
  observation.update_status_ = UpdateStatus::kInvalidObservation;
  observation.nis_ = std::numeric_limits<double>::quiet_NaN();
  if (!observation.IsValidFor(state)) return false;
  observation.update_status_ = UpdateStatus::kInvalidPrior;
  if (!ValidCovariance(state.covariance_) ||
      state.timestamp_ != state.imu_.meas_ts_ns ||
      !state.imu_.acc.allFinite() || !state.imu_.gyr.allFinite() ||
      std::abs(state.nominal_state_.q().norm() - 1.0) > 1e-9)
    return false;
  observation.update_status_ = UpdateStatus::kSingularInnovation;
  const auto& h = observation.observation_matrix_;
  const auto& r = observation.noise_covariance_;
  const Eigen::MatrixXd pht = state.covariance_ * h.transpose();
  Eigen::MatrixXd innovation = h * pht + r;
  innovation = (0.5 * innovation + 0.5 * innovation.transpose()).eval();
  if (!innovation.allFinite()) return false;
  Eigen::LLT<Eigen::MatrixXd> factor(innovation);
  if (factor.info() != Eigen::Success) return false;
  const double nis =
      observation.residual_.dot(factor.solve(observation.residual_));
  if (!std::isfinite(nis) || nis < 0.0) return false;
  observation.nis_ = nis;
  if (nis > observation.max_nis_) {
    observation.update_status_ = UpdateStatus::kInnovationRejected;
    return false;
  }
  observation.update_status_ = UpdateStatus::kInvalidCorrection;
  const Eigen::MatrixXd gain = factor.solve(pht.transpose()).transpose();
  const ErrorState::ErrorVector delta = gain * observation.residual_;
  if (!gain.allFinite() || !delta.allFinite()) return false;

  SensorState next = state;
  if (!next.nominal_state_.InjectError(ErrorState(delta))) return false;
  const Covariance a = Covariance::Identity() - gain * h;
  const Covariance posterior =
      a * state.covariance_ * a.transpose() + gain * r * gain.transpose();

  // q_true = q_nom Exp(error_theta). After injecting delta_theta the new error
  // derivative is the SO(3) right Jacobian Jr(delta_theta).
  const Eigen::Vector3d rotation = delta.segment<3>(StateLayout::ErrorRotation);
  const double theta = rotation.stableNorm();
  const double theta2 = theta * theta;
  if (!std::isfinite(theta2)) return false;
  const double c1 = theta < 1e-6 ? 0.5 - theta2 / 24.0 + theta2 * theta2 / 720.0
                                 : (1.0 - std::cos(theta)) / theta2;
  const double c2 = theta < 1e-6
                        ? 1.0 / 6.0 - theta2 / 120.0 + theta2 * theta2 / 5040.0
                        : (theta - std::sin(theta)) / (theta2 * theta);
  const Eigen::Matrix3d skew = Skew(rotation);
  Covariance reset = Covariance::Identity();
  reset.block<3, 3>(StateLayout::ErrorRotation, StateLayout::ErrorRotation) =
      Eigen::Matrix3d::Identity() - c1 * skew + c2 * skew * skew;
  const Covariance covariance = reset * posterior * reset.transpose();
  next.covariance_ = 0.5 * covariance + 0.5 * covariance.transpose();
  if (!ValidCovariance(next.covariance_)) return false;
  state = std::move(next);
  observation.update_status_ = UpdateStatus::kAccepted;
  return true;
}

void Filter::StoreState() {
  const uint64_t time = state().timestamp_;
  states_.insert_or_assign(time, state());
  if (!changed_from_ || time < *changed_from_) changed_from_ = time;
}

void Filter::PruneHistory() {
  if (imus_.size() <= imu_history_capacity_) return;
  imus_.pop_front();
  const uint64_t checkpoint = imus_.front().meas_ts_ns;
  // 最早保留的 IMU 后验已吸收同刻及更早的观测。
  states_.erase(states_.begin(), states_.lower_bound(checkpoint));
  observations_.erase(observations_.begin(),
                      observations_.upper_bound(checkpoint));
}

std::optional<SensorState> Filter::StateAt(uint64_t timestamp) const {
  const auto found = states_.find(timestamp);
  if (found != states_.end()) return found->second;
  auto after = states_.upper_bound(timestamp);
  if (after == states_.begin() || after == states_.end()) return std::nullopt;
  const auto base = std::prev(after)->second;
  const std::vector<Imu> samples{base.imu_, after->second.imu_};
  auto imu = InterpolateImu(samples, timestamp);
  Predictor predictor;
  if (!imu || !predictor.SetNoiseCovariance(predictor_.noise_covariance()) ||
      !predictor.SetState(base) || !predictor.Predict(*imu))
    return std::nullopt;
  return predictor.state();
}

void Filter::MergeOptimizedHistory(const std::vector<SensorState>& nodes,
                                   const std::vector<Imu>& imus) {
  auto imu = imus.begin();
  for (size_t i = 1; i < nodes.size(); ++i) {
    const auto& left = nodes[i - 1];
    const auto& right = nodes[i];
    const auto& a = left.nominal_state_;
    const auto& b = right.nominal_state_;
    states_.try_emplace(left.timestamp_, left);
    for (; imu != imus.end() && imu->meas_ts_ns < right.timestamp_; ++imu) {
      if (imu->meas_ts_ns <= left.timestamp_) continue;
      const double alpha = double(imu->meas_ts_ns - left.timestamp_) /
                           (right.timestamp_ - left.timestamp_);
      auto state = left;
      state.timestamp_ = imu->meas_ts_ns;
      state.imu_ = *imu;
      auto& x = state.nominal_state_;
      x.set_p((1 - alpha) * a.p() + alpha * b.p());
      x.set_v((1 - alpha) * a.v() + alpha * b.v());
      x.set_q(a.q().slerp(alpha, b.q()));
      x.set_bg((1 - alpha) * a.bg() + alpha * b.bg());
      x.set_ba((1 - alpha) * a.ba() + alpha * b.ba());
      state.covariance_ = (1 - alpha) * left.covariance_ + alpha * right.covariance_;
      states_.try_emplace(state.timestamp_, std::move(state));
    }
  }
  if (!nodes.empty()) {
    states_.try_emplace(nodes.back().timestamp_, nodes.back());
    changed_from_ = std::min(changed_from_.value_or(nodes.front().timestamp_),
                             nodes.front().timestamp_);
  }
}

std::optional<uint64_t> Filter::TakeChangedTime() {
  return std::exchange(changed_from_, std::nullopt);
}

void Filter::Reset() {
  Predictor fresh;
  fresh.SetNoiseCovariance(predictor_.noise_covariance());
  predictor_ = std::move(fresh);
  states_.clear();
  observations_.clear();
  imus_.clear();
  initialization_time_ = 0;
  changed_from_.reset();
}

}  // namespace SLAM::Localization
