#pragma once
#include <Eigen/Core>
#include <cstddef>
#include <type_traits>

namespace SLAM::Localization {
enum class CovarianceMode { kDiagonal, kFull };
enum class StatisticsNormalization { kSample, kPopulation };

// 流式计算均值和散布。滑窗由调用方持有，移除时传入实际出窗的样本。
template <int N, CovarianceMode Mode = CovarianceMode::kDiagonal>
class SampleStatistics {
 public:
  using Vector = Eigen::Matrix<double, N, 1>;
  using Matrix = Eigen::Matrix<double, N, N>;

  std::size_t Count() const { return count_; }
  const Vector& Mean() const { return mean_; }

  void Add(const Vector& sample) {
    const Vector delta = sample - mean_;
    mean_ += delta / ++count_;
    if constexpr (Mode == CovarianceMode::kDiagonal) {
      scatter_ += delta.cwiseProduct(sample - mean_);
    } else {
      const double weight = double(count_ - 1) / count_;
      scatter_.noalias() += weight * delta * delta.transpose();
    }
  }

  void Remove(const Vector& sample) {
    if (count_ <= 1) {
      *this = {};
      return;
    }
    const Vector delta = sample - mean_;
    mean_ -= delta / --count_;
    if constexpr (Mode == CovarianceMode::kDiagonal) {
      scatter_ -= delta.cwiseProduct(sample - mean_);
      scatter_ = scatter_.cwiseMax(0.);
    } else {
      const double weight = double(count_ + 1) / count_;
      scatter_.noalias() -= weight * delta * delta.transpose();
    }
  }

  Vector Variance(StatisticsNormalization normalization =
                      StatisticsNormalization::kSample) const {
    if (count_ < 2) return Vector::Zero();
    const double divisor = Divisor(normalization);
    if constexpr (Mode == CovarianceMode::kDiagonal)
      return (scatter_ / divisor).cwiseMax(0.);
    else
      return (scatter_.diagonal() / divisor).cwiseMax(0.);
  }

  Vector StandardDeviation() const { return Variance().cwiseSqrt(); }

  Matrix Covariance(StatisticsNormalization normalization =
                        StatisticsNormalization::kSample) const {
    if constexpr (Mode == CovarianceMode::kDiagonal) {
      return Variance(normalization).asDiagonal();
    } else {
      if (count_ < 2) return Matrix::Zero();
      Matrix covariance = scatter_ / Divisor(normalization);
      covariance.diagonal() = covariance.diagonal().cwiseMax(0.);
      return covariance;
    }
  }

 private:
  using Scatter =
      std::conditional_t<Mode == CovarianceMode::kDiagonal, Vector, Matrix>;

  double Divisor(StatisticsNormalization normalization) const {
    return normalization == StatisticsNormalization::kPopulation ? count_
                                                                 : count_ - 1;
  }

  std::size_t count_ = 0;
  Vector mean_ = Vector::Zero();
  Scatter scatter_ = Scatter::Zero();
};
}  // namespace SLAM::Localization
