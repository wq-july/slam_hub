#include "common/transform/reference_projector.hpp"

#include "common/transform/coordinate.hpp"

namespace SLAM::Localization {
ReferenceProjector::ReferenceProjector(const Eigen::Isometry3d& ext,
                                       const Eigen::Vector3d& lever)
    : reference_to_imu_(ext), antenna_in_imu_(lever) {}
void ReferenceProjector::Observe(const ReferenceState& ref) {
  if (!ref.geodetic || !ref.position.allFinite() ||
      !ref.orientation.coeffs().allFinite() ||
      std::abs(ref.orientation.norm() - 1) > 1e-9)
    return;
  std::lock_guard<std::mutex> lock(mutex_);
  if (height_offset_) return;
  anchors_.insert_or_assign(ref.timestamp, ref);
  ResolveHeight();
  while (anchors_.size() > 4000) anchors_.erase(anchors_.begin());
}
void ReferenceProjector::ResolveHeight() const {
  if (height_offset_) return;
  auto* coordinates = CoordinateTrans::GetInstance();
  Eigen::Vector3d origin;
  bool ellipsoid;
  if (!coordinates->GetOrigin(&origin, &ellipsoid) || anchors_.empty()) return;
  if (anchors_.begin()->second.height_is_ellipsoidal == ellipsoid) {
    height_offset_ = 0;
    anchors_.clear();
    return;
  }
  const auto time = coordinates->OriginTimestamp();
  if (!time) return;  // 没有同步覆盖时不伪造高度对齐。
  auto right = anchors_.lower_bound(time);
  if (right == anchors_.end()) return;
  auto sample = right->second;
  if (right->first != time) {
    if (right == anchors_.begin()) return;
    const auto left = std::prev(right);
    if (right->first - left->first > 100'000'000 ||
        left->second.height_is_ellipsoidal != sample.height_is_ellipsoidal)
      return;
    const double a = double(time - left->first) / (right->first - left->first);
    sample.position = (1 - a) * left->second.position + a * sample.position;
    sample.orientation = left->second.orientation.slerp(a, sample.orientation);
  }
  // 比较同一物理点（天线）的高度，避免把已知杆臂也归入高度基准差。
  const Eigen::Vector3d antenna_in_reference =
      reference_to_imu_.inverse() * antenna_in_imu_;
  height_offset_ = sample.position.z() +
                   (sample.orientation * antenna_in_reference).z() - origin.z();
  LOG(INFO) << "INS 与 GNSS 共用 ENU 原点，高度基准差已按原点时刻固定: "
            << *height_offset_ << " m；未使用里程计轨迹拟合";
  anchors_.clear();
}
std::optional<double> ReferenceProjector::height_offset() const {
  std::lock_guard<std::mutex> lock(mutex_);
  ResolveHeight();
  return height_offset_;
}
std::optional<DisplayPose> ReferenceProjector::Project(
    const ReferenceState& ref) const {
  Eigen::Vector3d position = ref.position;
  if (ref.geodetic) {
    Eigen::Vector3d origin;
    bool ellipsoid;
    auto* coordinates = CoordinateTrans::GetInstance();
    if (!coordinates->GetOrigin(&origin, &ellipsoid)) return {};
    if (ref.height_is_ellipsoidal != ellipsoid) {
      const auto offset = height_offset();
      if (!offset) return {};
      position.z() -= *offset;
    }
    if (!coordinates->ProjectPosition(position, ellipsoid, &position))
      return {};
  }
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = ref.orientation.toRotationMatrix();
  pose.translation() = position;
  pose = pose * reference_to_imu_.inverse();
  return DisplayPose{ref.timestamp, pose.translation(),
                     Eigen::Quaterniond(pose.linear())};
}
}  // namespace SLAM::Localization
