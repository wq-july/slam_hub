#pragma once
#include <Eigen/Core>
#include <cstddef>

namespace SLAM::Localization {
template <int N>
struct RunningStatistics {
  using Vector = Eigen::Matrix<double, N, 1>;
  std::size_t count = 0;
  Vector mean = Vector::Zero(), m2 = Vector::Zero();

  void Add(const Vector& sample) {
    const Vector delta = sample - mean;
    mean += delta / ++count;
    m2 += delta.cwiseProduct(sample - mean);
  }
  Vector Variance() const {
    if (count < 2) return Vector::Zero();
    return (m2 / (count - 1)).cwiseMax(0.);
  }
};
}  // namespace SLAM::Localization
