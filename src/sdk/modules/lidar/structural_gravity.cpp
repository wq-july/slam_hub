#include "modules/lidar/structural_gravity.hpp"

#include <Eigen/Eigenvalues>
#include <glog/logging.h>
#include <algorithm>
#include <cmath>

#include "common/sample_statistics.hpp"
#include "modules/imu/preintegration.hpp"
#include "modules/lidar/lidar_processor.hpp"

namespace SLAM::Localization {
Eigen::Matrix<double, 3, 2> StructuralGravityMeasurement::Tangent() const {
  Eigen::Matrix<double, 3, 2> basis;
  basis.col(0) = up.unitOrthogonal();
  basis.col(1) = up.cross(basis.col(0));
  return basis;
}

std::optional<StructuralGravityMeasurement> StructuralGravity::Estimate(
    const std::vector<LidarSample>& points,
    const Eigen::Vector3d& approximate_up) const {
  if (!config_.structural_gravity_enabled || !approximate_up.allFinite() ||
      approximate_up.norm() < .5)
    return {};
  const auto prior = approximate_up.normalized().eval();
  constexpr double kClusterCosine = .9961946980917455;  // 5°
  constexpr double kInlierSine = .0523359562429438;  // 3°
  const double maximum_angle = config_.structural_gravity_max_angle_rad;
  struct Cluster {
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();
    SampleStatistics<3> positions;
  };
  std::vector<Cluster> clusters;
  for (const auto& point : points) {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(point.covariance);
    if (eigen.info() != Eigen::Success ||
        eigen.eigenvalues()[0] >= .2 * eigen.eigenvalues()[1])
      continue;
    Eigen::Vector3d normal = eigen.eigenvectors().col(0);
    if (std::abs(normal.dot(prior)) > std::sin(maximum_angle)) continue;
    auto cluster = std::find_if(clusters.begin(), clusters.end(),
        [&](const Cluster& candidate) {
          return std::abs(candidate.normal.normalized().dot(normal)) > kClusterCosine;
        });
    if (cluster == clusters.end()) {
      if (clusters.size() == 64) continue;
      clusters.emplace_back();
      cluster = std::prev(clusters.end());
    }
    if (cluster->normal.dot(normal) < 0) normal = -normal;
    cluster->normal += normal;
    cluster->positions.Add(point.position);
  }
  std::vector<Eigen::Vector3d> normals;
  for (const auto& cluster : clusters) {
    // 按方向计票，避免大墙上的大量相关邻域主导估计。
    if (cluster.positions.Count() >= 12 &&
        cluster.positions.Variance().sum() > .5)
      normals.push_back(cluster.normal.normalized());
  }
  if (normals.size() < 2) return {};
  Eigen::Vector3d best = prior;
  size_t best_count = 0;
  for (size_t i = 0; i < normals.size(); ++i) {
    for (size_t j = i + 1; j < normals.size(); ++j) {
      Eigen::Vector3d candidate = normals[i].cross(normals[j]);
      if (candidate.norm() < .4226182617406994) continue;  // 25°
      candidate.normalize();
      if (candidate.dot(prior) < 0) candidate = -candidate;
      if (candidate.dot(prior) < std::cos(maximum_angle)) continue;
      const size_t count = std::count_if(normals.begin(), normals.end(),
          [&](const Eigen::Vector3d& n) {
            return std::abs(n.dot(candidate)) < kInlierSine;
          });
      if (count > best_count) {
        best = candidate;
        best_count = count;
      }
    }
  }
  if (best_count < 2 || best_count * 5 < normals.size() * 3) return {};
  Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
  for (const auto& normal : normals)
    if (std::abs(normal.dot(best)) < kInlierSine)
      information.noalias() += normal * normal.transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(information);
  if (eigen.info() != Eigen::Success ||
      eigen.eigenvalues()[1] < .08 * information.trace())
    return {};
  StructuralGravityMeasurement measurement;
  measurement.up = eigen.eigenvectors().col(0);
  if (measurement.up.dot(prior) < 0) measurement.up = -measurement.up;
  if (measurement.up.dot(prior) < std::cos(maximum_angle)) return {};
  measurement.directions = best_count;
  const auto basis = measurement.Tangent();
  const Eigen::Matrix2d tangent_information =
      basis.transpose() * information * basis;
  const double scatter = std::max(1e-6,
      eigen.eigenvalues()[0] / std::max<size_t>(1, best_count - 2));
  // 立面竖直度和旋转外参误差保留共同下限，随点数增大也不消失。
  measurement.covariance = scatter * tangent_information.inverse();
  measurement.covariance.diagonal().array() +=
      std::pow(config_.structural_gravity_std_rad, 2);
  LOG_EVERY_T(INFO, 5) << "结构重力观测: directions=" << measurement.directions
                       << " up_imu=" << measurement.up.transpose()
                       << " sigma_deg="
                       << measurement.covariance.diagonal().cwiseSqrt().transpose() *
                              (180 / std::acos(-1.));
  return measurement;
}

Observation StructuralGravity::MakeObservation(
    uint64_t timestamp, const StructuralGravityMeasurement& measurement) {
  Observation observation;
  observation.timestamp_ = timestamp;
  observation.type_ = ObservationType::kStructuralGravity;
  observation.measurement_ = measurement.up;
  observation.noise_covariance_ = measurement.covariance;
  observation.max_nis_ = 25;
  observation.linearize_ = [basis = measurement.Tangent()](
      const NominalState& state, const Eigen::VectorXd& z,
      Eigen::VectorXd& residual, ObservationMatrix& h) {
    if (z.size() != 3) return false;
    const Eigen::Vector3d prediction =
        state.q().conjugate() * Eigen::Vector3d::UnitZ();
    if (prediction.dot(z) < .5) return false;
    residual = basis.transpose() * (z - prediction);
    h = ObservationMatrix::Zero(2, StateLayout::ErrorStateDim);
    h.block<2, 3>(0, StateLayout::ErrorRotation) =
        basis.transpose() * SkewMatrix(prediction);
    return true;
  };
  return observation;
}
}  // namespace SLAM::Localization
