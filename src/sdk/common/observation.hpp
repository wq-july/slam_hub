#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <utility>

#include "common/sensor/gnss.hpp"
#include "common/state.hpp"

namespace SLAM {
namespace Localization {

struct LidarObservationData;

enum class ObservationType {
  kUnknown,
  kVision,
  kLidar,
  kRadar,
  kWheelSpeed,
  kGnss,
  kGnssVelocity,
  kZeroVelocity,
  kStructuralGravity,
  kOther,
  kGnssPositionHeading
};

// Outcome of the most recent correction. Recomputed whenever a historical
// observation is applied against a new prior.
enum class UpdateStatus {
  kNotProcessed,
  kAccepted,
  kLinearizationFailed,
  kInvalidPrior,
  kInvalidObservation,
  kSingularInnovation,
  kInvalidCorrection,
  kInnovationRejected
};

// 单时刻观测，可携带测量模型入队，再在对齐状态处线性化。
// 各传感器模块负责坐标变换、外参补偿和线性化，滤波器统一使用：
//   r ≈ H δx + n，E[n nᵀ] = R
//   S = H P Hᵀ + R，K = P Hᵀ S⁻¹，δx = K r
// 协方差使用 Joseph 形式（假设观测噪声与先验误差不相关）：
//   A = I - K H，P_post = A P Aᵀ + K R Kᵀ
// 其中 P 为更新前的协方差；计算 K 时用分解求解，避免显式求逆。
// 精确算术下，P/R 半正定则 P_post 半正定；P/R 均正定则 P_post 正定。
// 浮点计算后需对称化并检查数值有效性；对称化本身不保证正定。
// ESKF 注入 δx 后还需按右乘误差重置：P_new = J_reset P_post J_resetᵀ，
// 将协方差变换到新名义状态的误差坐标系，再对称化并检查。
// H 的列顺序为 [δp, δv, δθ, δbg, δba, δk_w]，姿态误差采用右乘约定。
// 此处不执行滤波或时间对齐。默认空观测无效。
struct Observation {
  struct Information {
    Covariance matrix = Covariance::Zero();
    ErrorState::ErrorVector vector = ErrorState::ErrorVector::Zero();
    double cost = 0;
    size_t rows = 0;
  };
  // 大量独立几何残差直接累积为状态维度的信息，避免分配 m×m 噪声。
  // 模型捕获不可变历史目标，不访问实时地图。
  std::function<bool(const NominalState&, Information&)> information_model_;
  // 模型输出 r、H；必须与 measurement_ 和 noise_covariance_ 的定义一致。
  // 队列可能跨线程保存模型，捕获的外参等上下文应按值保存。
  using LinearizationFunction =
      std::function<bool(const NominalState&, const Eigen::VectorXd&,
                         Eigen::VectorXd&, ObservationMatrix&)>;

  // 测量时刻，也是线性化状态时刻；与 Imu::meas_ts_ns 同一时间基准。
  uint64_t timestamp_ = 0;
  ObservationType type_ = ObservationType::kUnknown;
  uint32_t sensor_id_ = 0;  // 区分同类型的多个传感器，由调用者分配。
  std::shared_ptr<const Gnss> gnss_fix_;
  std::shared_ptr<const LidarObservationData> lidar_;

  // z：用于本次观测建模的测量值。坐标系、单位和排列由传感器模块定义。
  // 保留它用于诊断和重新建模；滤波更新直接使用 residual_。
  Eigen::VectorXd measurement_;

  // r：在 linearization_state_ 处计算的创新/残差，符号为“测量 - 预测”。
  // 欧氏观测为 z - h(x)；角度应处理周期，姿态应使用 SO(3) 对数残差。
  // 维度 m 可以与 z 不同，例如四元数测量 4 维、旋转残差 3 维。
  Eigen::VectorXd residual_;

  // H：m×16，满足 r(x ⊞ δx) ≈ r(x) - H δx。
  // 欧氏观测时 H = ∂h(x ⊞ δx)/∂δx，不能直接乘 17 维名义状态。
  ObservationMatrix observation_matrix_;

  // R：m×m，残差空间中的单次测量噪声协方差，允许相关项。
  // 若对原始测量做了变换，也需将其噪声映射到残差空间。
  // 不同于 IMU 连续时间 NoiseCovariance，这里不乘 dt。
  Eigen::MatrixXd noise_covariance_;

  // Optional innovation consistency test. Infinity preserves ungated updates.
  double max_nis_ = std::numeric_limits<double>::infinity();
  // 可选先验膨胀策略：可信绝对位置观测避免被过小 P 压制。
  // 滤波器对整行/整列作合同缩放，保留交叉相关和半正定性；0 为关闭。
  Eigen::Vector3d prior_position_std_floor_ = Eigen::Vector3d::Zero();

  // 生成 r、H、R 时使用的名义状态快照，不复制状态协方差 P。
  // 更新时 P 来自滤波器。同时间戳的前一观测也可能改变名义状态，
  // 此时必须重新生成本观测，或在同一基准下联合更新，不能直接复用。
  // 涉及历史位姿/地图点的约束需由观测模块消元或转成当前状态约束。
  NominalState linearization_state_;

  // 可选：尚无对齐状态时，只填 z、R 和此模型；r/H 留空，IsValid 为 false。
  // 已有 r/H 的观测也可保留模型，以便前一次更新后重新线性化。
  LinearizationFunction linearize_;

  // Lightweight results only. Filter owns the state/covariance; no snapshots
  // are duplicated here.
  // NIS is NaN until the innovation can be evaluated, including early failures.
  UpdateStatus update_status_ = UpdateStatus::kNotProcessed;
  double nis_ = std::numeric_limits<double>::quiet_NaN();

  Eigen::Index dimension() const { return residual_.size(); }

  // 同时间戳按平均观测方差降序更新。没有显式协方差的信息观测排在最后。
  static double UpdatePriority(const Observation& observation);

  // 仅检查 z、R，可用于待线性化观测的入队检查。
  bool IsMeasurementValid() const;

  // 必须先将状态对齐到 timestamp_；成功时替换 r/H 和状态快照。
  // 无模型时仅检查已有线性化是否适用；成功时清除旧更新结果。
  // 返回 false 时观测保持不变。
  bool Linearize(const SensorState& state);

  // 检查非空、维度、有限性和 R 的对称半正定性（允许舍入误差）。
  // 不检查传感器模型本身是否正确，也不保证 S 可逆，更新时仍需检查分解。
  bool IsValid() const;

  // 同时检查观测有效、时间戳一致及名义状态与线性化快照完全一致。
  // 采用保守的逐分量比较，调用者应直接保存实际使用的状态快照。
  // 不比较 P：它由滤波器维护，不属于观测线性化基准。
  bool IsValidFor(const SensorState& state) const;
};

}  // namespace Localization
}  // namespace SLAM
