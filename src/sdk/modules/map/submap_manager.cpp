#include "modules/map/submap_manager.hpp"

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
  if (submaps_.empty() || submaps_.back().keyframes->size() >= config_.submap_keyframes ||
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
  if (!submap.keyframes.unique())
    submap.keyframes = std::make_shared<std::vector<DisplayPose>>(*submap.keyframes);
  keyframes_.emplace(time, Keyframe{submaps_.size() - 1, submap.keyframes->size()});
  submap.keyframes->push_back(
      {time, local_pose.translation(), Eigen::Quaterniond(local_pose.linear())});
  submap.snapshot.reset();
  dirty_.insert(submaps_.size() - 1);
  return submaps_.size();
}
std::optional<Eigen::Isometry3d> SubmapManager::KeyframePose(
    uint64_t time) const {
  auto it = keyframes_.find(time);
  if (it == keyframes_.end()) return {};
  const auto& submap = submaps_[it->second.submap];
  const auto& pose = (*submap.keyframes)[it->second.index];
  Eigen::Isometry3d local = Eigen::Isometry3d::Identity();
  local.linear() = pose.orientation.toRotationMatrix();
  local.translation() = pose.position;
  return submap.anchor * local;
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
  auto* submap = SubmapAt(t);
  if (!submap) return;
  auto& s = *submap;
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
SubmapManager::Submap* SubmapManager::SubmapAt(uint64_t time) {
  const auto it = std::upper_bound(
      submaps_.begin(), submaps_.end(), time,
      [](uint64_t stamp, const Submap& submap) { return stamp < submap.time; });
  return it == submaps_.begin() ? nullptr : &*std::prev(it);
}

void SubmapManager::AddLoopFix(LoopGnssFix fix) {
  if (auto* submap = SubmapAt(fix.time)) submap->loop_fixes.push_back(std::move(fix));
}

SubmapGraph SubmapManager::GraphSnapshot(uint64_t generation) const {
  SubmapGraph graph{generation, FirstActiveSubmap(), {}, {}};
  graph.nodes.reserve(submaps_.size());
  for (const auto& submap : submaps_)
    graph.nodes.push_back({submap.anchor, submap.from_previous, submap.fixes,
                           submap.loop_fixes, submap.snapshot, submap.time,
                           submap.keyframes});
  return graph;
}

bool SubmapManager::ApplyGraph(const SubmapGraphResult& result) {
  if (result.first_active >= submaps_.size()) return false;
  const auto unchanged = [&](std::size_t index, const Eigen::Isometry3d& pose) {
    if (index >= submaps_.size()) return false;
    const Eigen::Isometry3d change = pose.inverse() * submaps_[index].anchor;
    return change.translation().norm() <= .10 &&
           RotationLog(Eigen::Quaterniond(change.linear())).norm() <= .01745;
  };
  if (!unchanged(result.first_active, result.boundary)) return false;
  for (const auto& [index, pose] : result.fixed_loop_nodes)
    if (!unchanged(index, pose)) return false;
  const auto first_active = FirstActiveSubmap();
  // 校验整个结果后一次提交，旧快照不能覆盖新优化或活动地图。
  for (const auto& anchor : result.anchors)
    if (anchor.index >= first_active || !anchor.after.matrix().allFinite() ||
        !submaps_[anchor.index].anchor.matrix().isApprox(anchor.before.matrix(), 1e-10))
      return false;
  for (const auto& anchor : result.anchors) {
    submaps_[anchor.index].anchor = anchor.after;
    dirty_.insert(anchor.index);
  }
  return !result.anchors.empty();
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
    result.push_back({i + 1, s.time, s.anchor, s.snapshot, s.keyframes});
  }
  dirty_.clear();
  return result;
}
}  // namespace SLAM::Localization
