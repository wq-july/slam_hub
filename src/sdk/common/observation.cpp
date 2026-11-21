#include "common/observation.hpp"

#include <Eigen/Eigenvalues>
#include <cmath>

namespace SLAM::Localization {
double Observation::UpdatePriority(const Observation& observation) {
  const auto diagonal = observation.noise_covariance_.diagonal();
  if (diagonal.size() > 0) {
    const double variance = (diagonal.array() / double(diagonal.size())).sum();
    if (std::isfinite(variance)) return variance;
  }
  return -std::numeric_limits<double>::infinity();
}

bool Observation::IsMeasurementValid() const {
  if (!prior_position_std_floor_.allFinite() ||
      (prior_position_std_floor_.array() < 0).any() ||
      (prior_position_std_floor_.array() > 10).any())
    return false;
  if (information_model_) return type_ == ObservationType::kLidar;
  if (measurement_.size() == 0 || noise_covariance_.rows() == 0 ||
      noise_covariance_.rows() != noise_covariance_.cols() ||
      !measurement_.allFinite() || !noise_covariance_.allFinite() ||
      !(max_nis_ > 0.0)) {
    return false;
  }

  // 缩放后检查，避免容差随协方差的量纲和大小失真。
  const double scale = noise_covariance_.cwiseAbs().maxCoeff();
  if (scale == 0.0) return true;
  const Eigen::MatrixXd scaled = noise_covariance_ / scale;
  if ((scaled - scaled.transpose()).cwiseAbs().maxCoeff() > 1e-12) {
    return false;
  }
  const Eigen::MatrixXd symmetric = 0.5 * scaled + 0.5 * scaled.transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(symmetric,
                                                        Eigen::EigenvaluesOnly);
  return solver.info() == Eigen::Success &&
         solver.eigenvalues().minCoeff() >= -1e-12;
}

bool Observation::IsValid() const {
  const Eigen::Index dim = dimension();
  return dim > 0 && observation_matrix_.rows() == dim &&
         noise_covariance_.rows() == dim && residual_.allFinite() &&
         observation_matrix_.allFinite() && linearization_state_.AllFinite() &&
         IsMeasurementValid();
}

bool Observation::Linearize(const SensorState& state) {
  if (!linearize_) {
    if (!IsValidFor(state)) return false;
    update_status_ = UpdateStatus::kNotProcessed;
    nis_ = std::numeric_limits<double>::quiet_NaN();
    return true;
  }
  if (timestamp_ != state.timestamp_ || !state.nominal_state_.AllFinite() ||
      !IsMeasurementValid())
    return false;
  Observation next = *this;
  next.residual_.resize(0);
  next.observation_matrix_.resize(0, StateLayout::ErrorStateDim);
  if (!next.linearize_(state.nominal_state_, next.measurement_, next.residual_,
                       next.observation_matrix_))
    return false;
  next.linearization_state_ = state.nominal_state_;
  if (!next.IsValid()) return false;
  next.update_status_ = UpdateStatus::kNotProcessed;
  next.nis_ = std::numeric_limits<double>::quiet_NaN();
  *this = std::move(next);
  return true;
}

bool Observation::IsValidFor(const SensorState& state) const {
  return timestamp_ == state.timestamp_ &&
         linearization_state_.vector() == state.nominal_state_.vector() &&
         IsValid();
}

}  // namespace SLAM::Localization
