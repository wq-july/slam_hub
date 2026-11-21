#include "modules/map/neighborhood_covariance.hpp"

#include <Eigen/Eigenvalues>
#include <cmath>
#include <stdexcept>

namespace SLAM::Localization {

bool NeighborhoodCovarianceOptions::IsValid() const {
  return min_points >= 3 && std::isfinite(relative_degeneracy_threshold) &&
         relative_degeneracy_threshold > 0 &&
         relative_degeneracy_threshold < 1 && std::isfinite(normal_weight) &&
         normal_weight > 0 && normal_weight < 1;
}

std::optional<NeighborhoodCovariance> EstimateNeighborhoodCovariance(
    const std::vector<Eigen::Vector3d>& points,
    const NeighborhoodCovarianceOptions& options) {
  if (!options.IsValid())
    throw std::invalid_argument("Invalid covariance options");
  if (points.size() < options.min_points) return std::nullopt;
  // 在局部原点附近累计，避免大世界坐标下二阶矩相减造成精度损失。
  const Eigen::Vector3d origin = points.front();
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto& point : points) {
    if (!point.allFinite()) return std::nullopt;
    mean += point - origin;
  }
  mean /= static_cast<double>(points.size());
  NeighborhoodCovariance result;
  result.centroid = origin + mean;
  result.point_count = points.size();
  for (const auto& point : points) {
    const Eigen::Vector3d delta = (point - origin) - mean;
    result.covariance.noalias() += delta * delta.transpose();
  }
  result.covariance /= static_cast<double>(points.size());
  if (!result.centroid.allFinite() || !result.covariance.allFinite())
    return std::nullopt;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(result.covariance);
  if (solver.info() != Eigen::Success) return std::nullopt;
  const auto& values = solver.eigenvalues();
  const double threshold = values[2] * options.relative_degeneracy_threshold;
  // 排除重合、共线及法向不可辨识的邻域，避免任意选取法向。
  if (!(values[2] > 0) || !(values[1] > threshold) ||
      !(values[1] - values[0] > threshold))
    return std::nullopt;
  result.gicp_covariance =
      solver.eigenvectors() *
      Eigen::Vector3d(options.normal_weight, 1, 1).asDiagonal() *
      solver.eigenvectors().transpose();
  return result;
}

}  // 命名空间 SLAM::Localization
