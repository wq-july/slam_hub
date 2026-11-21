#pragma once
#include <map>
#include <mutex>

#include "common/pose_sample.hpp"
#include "common/reference.hpp"

namespace SLAM::Localization {
// 仅用于输出：共用 GNSS 地理原点和标定外参，不读取或拟合里程计轨迹。
// 两套高度基准不同时，在原点时刻匹配一次高度；该处理绝不写入滤波器。
class ReferenceProjector {
 public:
  ReferenceProjector(
      const Eigen::Isometry3d& reference_to_imu = Eigen::Isometry3d::Identity(),
      const Eigen::Vector3d& antenna_in_imu = Eigen::Vector3d::Zero());
  void Observe(const ReferenceState& reference);
  std::optional<DisplayPose> Project(const ReferenceState& reference) const;
  std::optional<double> height_offset() const;

 private:
  void ResolveHeight() const;
  const Eigen::Isometry3d reference_to_imu_;
  const Eigen::Vector3d antenna_in_imu_;
  mutable std::mutex mutex_;
  mutable std::map<uint64_t, ReferenceState> anchors_;
  mutable std::optional<double> height_offset_;
};
}  // namespace SLAM::Localization
