#include "modules/map/submap_manager.hpp"

#include <ceres/ceres.h>
#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "modules/imu/preintegration.hpp"

namespace SLAM::Localization {
Eigen::Isometry3d StatePose(const NominalState& state) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = state.q().toRotationMatrix();
  pose.translation() = state.p();
  return pose;
}
SubmapManager::SubmapManager(const MappingConfig& config) : config_(config) {
  if (!config.IsValid()) throw std::invalid_argument("Invalid submap config");
}
void SubmapManager::Reset() {
  submaps_.clear();
  keyframes_.clear();
  dirty_.clear();
  optimized_at_ = 0;
  discarded_geometry_ = 0;
  local_window_start_.reset();
}
void SubmapManager::SetLocalWindowStart(uint64_t time) {
  local_window_start_ = time;
}
void SubmapManager::DiscardInactiveGeometry() {
  const auto first = FirstActiveSubmap();
  while (discarded_geometry_ < first) {
    auto& submap = submaps_[discarded_geometry_];
    submap.cells.clear();
    submap.snapshot.reset();
    dirty_.erase(discarded_geometry_++);
  }
}
std::size_t SubmapManager::FirstActiveSubmap() const {
  if (submaps_.empty()) return 0;
  if (local_window_start_) {
    const auto first = keyframes_.lower_bound(*local_window_start_);
    if (first != keyframes_.end()) return first->second.submap;
  }
  return submaps_.size() - 1;
}
Eigen::Isometry3d SubmapManager::LocalPose(
    const Eigen::Isometry3d& pose) const {
  return submaps_.empty() ? pose : submaps_.back().anchor.inverse() * pose;
}
bool SubmapManager::ShouldInsert(uint64_t t, const Eigen::Isometry3d& pose,
                                 bool stopped) const {
  if (keyframes_.empty()) return true;
  if (stopped || t <= keyframes_.rbegin()->first ||
      t - keyframes_.rbegin()->first <
          uint64_t(config_.keyframe_min_interval_s * 1e9))
    return false;
  const auto old = KeyframePose(keyframes_.rbegin()->first);
  const auto delta = old->inverse() * pose;
  return delta.translation().norm() >= config_.keyframe_distance_m ||
         RotationLog(Eigen::Quaterniond(delta.linear())).norm() >=
             config_.keyframe_angle_rad;
}
uint64_t SubmapManager::Insert(uint64_t time, const PointCloud::PclCloud& cloud,
                               const Eigen::Isometry3d& pose) {
  if (!keyframes_.empty() && time <= keyframes_.rbegin()->first)
    throw std::invalid_argument("Submap keyframe time must increase");
  if (submaps_.empty() || submaps_.back().frames >= config_.submap_keyframes ||
      LocalPose(pose).translation().norm() >= config_.submap_distance_m) {
    Submap s;
    s.time = time;
    s.anchor = pose;
    if (!submaps_.empty())
      s.from_previous = submaps_.back().anchor.inverse() * pose;
    submaps_.push_back(std::move(s));
  }
  auto& submap = submaps_.back();
  const auto local_pose = submap.anchor.inverse() * pose;
  for (const auto& p : cloud) {
    const Eigen::Vector3d local = local_pose * Eigen::Vector3d(p.x, p.y, p.z);
    if (!local.allFinite() || !std::isfinite(p.intensity)) continue;
    std::array<int64_t, 3> key;
    bool valid = true;
    for (int j = 0; j < 3; ++j) {
      const long double value = std::floor(static_cast<long double>(local[j]) /
                                           config_.submap_voxel_size_m);
      if (value < -std::ldexp(1.L, 63) || value >= std::ldexp(1.L, 63)) {
        valid = false;
        break;
      }
      key[j] = int64_t(value);
    }
    if (valid)
      submap.cells.try_emplace(key, local.x(), local.y(), local.z(),
                               p.intensity);
  }
  ++submap.frames;
  submap.snapshot.reset();
  keyframes_.emplace(time, Keyframe{submaps_.size() - 1, local_pose});
  dirty_.insert(submaps_.size() - 1);
  return submaps_.size();
}
std::optional<Eigen::Isometry3d> SubmapManager::KeyframePose(
    uint64_t time) const {
  auto it = keyframes_.find(time);
  if (it == keyframes_.end()) return {};
  return submaps_[it->second.submap].anchor * it->second.local;
}
void SubmapManager::ApplyNavigationCorrection(
    const Eigen::Isometry3d& correction) {
  if (submaps_.empty() || !correction.matrix().allFinite()) return;
  if ((correction.matrix() - Eigen::Matrix4d::Identity()).norm() < 1e-9) return;
  for (size_t i = FirstActiveSubmap(); i < submaps_.size(); ++i) {
    submaps_[i].anchor = correction * submaps_[i].anchor;
    dirty_.insert(i);
  }
}
void SubmapManager::AddGnss(uint64_t t, const Eigen::Vector3d& predicted,
                            const Eigen::Vector3d& measured,
                            const Eigen::Vector3d& sigma,
                            const Eigen::Isometry3d& correction) {
  if (submaps_.empty() || !predicted.allFinite() || !measured.allFinite() ||
      !sigma.allFinite() || (sigma.array() <= 0).any())
    return;
  auto it = std::upper_bound(
      submaps_.begin(), submaps_.end(), t,
      [](uint64_t time, const Submap& s) { return time < s.time; });
  if (it == submaps_.begin()) return;
  auto& s = *std::prev(it);
  if (s.last_fix && (t <= s.last_fix ||
                     t - s.last_fix < uint64_t(config_.gnss_period_s * 1e9)))
    return;
  const Eigen::Vector3d associated =
      size_t(&s - submaps_.data()) >= FirstActiveSubmap()
          ? correction * predicted
          : predicted;
  s.fixes.push_back({s.anchor.inverse() * associated, measured, sigma});
  s.last_fix = t;
}
namespace {
using V4 = Eigen::Matrix<double, 4, 1>;
Eigen::Isometry3d Shift(const Eigen::Isometry3d& pose, const double* p) {
  auto out = pose;
  out.translation() += Eigen::Map<const Eigen::Vector3d>(p);
  out.linear() =
      Eigen::AngleAxisd(p[3], Eigen::Vector3d::UnitZ()).toRotationMatrix() *
      pose.linear();
  return out;
}
struct Relative {
  Eigen::Isometry3d a, b, measurement;
  double position_std, yaw_std;
  bool operator()(const double* x, const double* y, double* out) const {
    const auto delta = Shift(a, x).inverse() * Shift(b, y);
    Eigen::Map<V4> r(out);
    r.head<3>() =
        (delta.translation() - measurement.translation()) / position_std;
    const auto rotation = measurement.linear().transpose() * delta.linear();
    r[3] = std::atan2(rotation(1, 0), rotation(0, 0)) / yaw_std;
    return r.allFinite();
  }
};
struct Absolute {
  Eigen::Isometry3d seed;
  Eigen::Vector3d point, measurement, sigma;
  bool operator()(const double* x, double* out) const {
    Eigen::Map<Eigen::Vector3d> r(out);
    r = (Shift(seed, x) * point - measurement).cwiseQuotient(sigma);
    return r.allFinite();
  }
};
}  // namespace
bool SubmapManager::Optimize(uint64_t t) {
  if (submaps_.size() < 2 ||
      (optimized_at_ &&
       (t <= optimized_at_ ||
        t - optimized_at_ < uint64_t(config_.graph_period_s * 1e9))))
    return false;
  optimized_at_ = t;
  std::vector<V4> parameters(submaps_.size(), V4::Zero());
  ceres::Problem problem;
  for (auto& x : parameters) problem.AddParameterBlock(x.data(), 4);
  // 所有仍被局部匹配使用的锚点服从同一前端修正，不能被后端分别旋转。
  const auto first_active = FirstActiveSubmap();
  for (size_t i = first_active; i < parameters.size(); ++i)
    problem.SetParameterBlockConstant(parameters[i].data());
  for (size_t i = 1; i < submaps_.size(); ++i)
    problem.AddResidualBlock(
        new ceres::NumericDiffCostFunction<Relative, ceres::CENTRAL, 4, 4, 4>(
            new Relative{submaps_[i - 1].anchor, submaps_[i].anchor,
                         submaps_[i].from_previous,
                         config_.relative_position_std_m,
                         config_.relative_yaw_std_rad}),
        new ceres::HuberLoss(3), parameters[i - 1].data(),
        parameters[i].data());
  for (size_t i = 0; i < submaps_.size(); ++i)
    for (const auto& fix : submaps_[i].fixes)
      problem.AddResidualBlock(
          new ceres::NumericDiffCostFunction<Absolute, ceres::CENTRAL, 3, 4>(
              new Absolute{submaps_[i].anchor, fix.local, fix.measurement,
                           fix.sigma}),
          new ceres::HuberLoss(3), parameters[i].data());
  ceres::Solver::Options options;
  options.max_num_iterations = 15;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE;
  options.num_threads = 1;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable()) return false;
  for (const auto& value : parameters)
    if (!value.allFinite()) return false;
  bool changed = false;
  for (size_t i = 0; i < first_active; ++i) {
    if (parameters[i].norm() < 1e-5) continue;
    submaps_[i].anchor = Shift(submaps_[i].anchor, parameters[i].data());
    dirty_.insert(i);
    changed = true;
  }
  return changed;
}
std::vector<SubmapUpdate> SubmapManager::TakeChanges() {
  std::vector<SubmapUpdate> result;
  for (auto i : dirty_) {
    auto& s = submaps_[i];
    if (!s.snapshot) {
      auto cloud = std::make_shared<PointCloud::PclCloud>();
      cloud->reserve(s.cells.size());
      for (const auto& [key, p] : s.cells) cloud->push_back(p);
      s.snapshot = std::move(cloud);
    }
    result.push_back({i + 1, s.time, s.anchor, s.snapshot});
  }
  dirty_.clear();
  return result;
}
}  // namespace SLAM::Localization
