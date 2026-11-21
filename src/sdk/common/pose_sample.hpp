#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <map>
#include <optional>

namespace SLAM::Localization {
struct DisplayPose {
  uint64_t timestamp;
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
};
// 参考位置线性插值、姿态 SLERP；不外推、不跨越超过 100 ms 的缺口。
inline std::optional<DisplayPose> InterpolateDisplayPose(
    const std::map<uint64_t, DisplayPose>& poses, uint64_t timestamp) {
  const auto right = poses.lower_bound(timestamp);
  if (right == poses.end()) return {};
  if (right->first == timestamp) return right->second;
  if (right == poses.begin()) return {};
  const auto left = std::prev(right);
  if (right->first - left->first > 100'000'000) return {};
  const double a =
      double(timestamp - left->first) / (right->first - left->first);
  return DisplayPose{
      timestamp, (1 - a) * left->second.position + a * right->second.position,
      left->second.orientation.slerp(a, right->second.orientation)};
}
}  // namespace SLAM::Localization
