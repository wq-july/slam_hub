#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <optional>
#include <vector>

namespace SLAM::Localization {

struct NeighborhoodCovarianceOptions {
  std::size_t min_points = 5;
  double relative_degeneracy_threshold = 1e-3;
  double normal_weight = 1e-3;
  bool IsValid() const;
};

struct NeighborhoodCovariance {
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  // GICP 方向权重矩阵，不是以平方米为单位的测量噪声。
  Eigen::Matrix3d gicp_covariance = Eigen::Matrix3d::Identity();
  std::size_t point_count = 0;
};

// 源点云与地图共用的邻域统计；无效、稀疏或退化邻域返回空值。
// 非法配置抛出 std::invalid_argument；输入点不被修改。
std::optional<NeighborhoodCovariance> EstimateNeighborhoodCovariance(
    const std::vector<Eigen::Vector3d>& points,
    const NeighborhoodCovarianceOptions& options = {});

}  // 命名空间 SLAM::Localization
