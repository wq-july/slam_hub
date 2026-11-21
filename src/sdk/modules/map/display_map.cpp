#include "modules/map/display_map.hpp"

#include <cmath>
#include <optional>
#include <stdexcept>

namespace SLAM::Localization {
namespace {
std::optional<DisplayMapKey> Key(const PointCloud::PointType& p, double size) {
  DisplayMapKey key;
  const double xyz[] = {p.x, p.y, p.z};
  for (int axis = 0; axis < 3; ++axis) {
    const long double value =
        std::floor(static_cast<long double>(xyz[axis]) / size);
    if (!std::isfinite(value) || value < -std::ldexp(1.L, 63) ||
        value >= std::ldexp(1.L, 63))
      return {};
    key[axis] = static_cast<int64_t>(value);
  }
  return key;
}
std::optional<DisplayMapKey> ChunkKey(const DisplayMapKey& cell, double size) {
  DisplayMapKey key;
  for (int axis = 0; axis < 3; ++axis) {
    const long double value =
        std::floor((static_cast<long double>(cell[axis]) + .5L) * size / 10.L);
    if (!std::isfinite(value) || value < -std::ldexp(1.L, 63) ||
        value >= std::ldexp(1.L, 63))
      return {};
    key[axis] = static_cast<int64_t>(value);
  }
  return key;
}
template <typename Cells>
std::shared_ptr<const PointCloud::PclCloud> Cloud(const Cells& cells) {
  auto cloud = std::make_shared<PointCloud::PclCloud>();
  cloud->header.frame_id = "enu";
  cloud->reserve(cells.size());
  for (const auto& [key, point] : cells) cloud->push_back(point);
  return cloud;
}
}  // namespace
DisplayMap::DisplayMap(double voxel_size_m) : voxel_size_m_(voxel_size_m) {
  if (!std::isfinite(voxel_size_m) || voxel_size_m <= 0)
    throw std::invalid_argument("Invalid display map voxel size");
}
DisplayMap::Frame DisplayMap::MakeFrame(
    const PointCloud::PclCloud& cloud) const {
  Frame frame;
  for (const auto& point : cloud) {
    const auto cell = Key(point, voxel_size_m_);
    if (!cell) continue;
    // 分块依据体素中心，避免不整除 10 m 的体素在块边界被重复保留。
    const auto chunk = ChunkKey(*cell, voxel_size_m_);
    if (chunk) frame[*chunk].try_emplace(*cell, point);
  }
  return frame;
}
void DisplayMap::SetFrame(uint64_t timestamp,
                          const PointCloud::PclCloud& cloud) {
  if (timestamp < committed_before_) return;
  auto frame = MakeFrame(cloud);
  auto it = active_.find(timestamp);
  if (it != active_.end())
    for (const auto& [chunk, cells] : it->second) dirty_.insert(chunk);
  for (const auto& [chunk, cells] : frame) dirty_.insert(chunk);
  active_.insert_or_assign(timestamp, std::move(frame));
}
void DisplayMap::CommitBefore(uint64_t timestamp) {
  committed_before_ = std::max(committed_before_, timestamp);
  auto end = active_.lower_bound(committed_before_);
  for (auto it = active_.begin(); it != end; ++it)
    for (const auto& [chunk, cells] : it->second) {
      auto& target = frozen_[chunk];
      target.insert(cells.begin(), cells.end());
      dirty_.insert(chunk);
    }
  active_.erase(active_.begin(), end);
}
void DisplayMap::SetSubmap(const SubmapUpdate& submap) {
  if (!submap.points || !submap.enu_from_submap.matrix().allFinite()) return;
  PointCloud::PclCloud cloud;
  cloud.reserve(submap.points->size());
  for (const auto& p : *submap.points) {
    const Eigen::Vector3d world =
        submap.enu_from_submap * Eigen::Vector3d(p.x, p.y, p.z);
    cloud.push_back(
        PointCloud::PointType(world.x(), world.y(), world.z(), p.intensity));
  }
  if (auto old = submaps_.find(submap.id); old != submaps_.end())
    for (const auto& [chunk, cells] : old->second) dirty_.insert(chunk);
  auto frame = MakeFrame(cloud);
  for (const auto& [chunk, cells] : frame) dirty_.insert(chunk);
  submaps_.insert_or_assign(submap.id, std::move(frame));
}
DisplayMap::Cells DisplayMap::CellsAt(const DisplayMapKey& chunk) const {
  Cells cells;
  if (auto it = frozen_.find(chunk); it != frozen_.end()) cells = it->second;
  for (const auto& [timestamp, frame] : active_)
    if (auto it = frame.find(chunk); it != frame.end())
      cells.insert(it->second.begin(), it->second.end());
  for (const auto& [id, frame] : submaps_)
    if (auto it = frame.find(chunk); it != frame.end())
      cells.insert(it->second.begin(), it->second.end());
  return cells;
}
DisplayMapChunks DisplayMap::TakeChanges() {
  DisplayMapChunks chunks;
  for (const auto& chunk : dirty_) chunks.emplace(chunk, Cloud(CellsAt(chunk)));
  dirty_.clear();
  return chunks;
}
PointCloud::PclCloud DisplayMap::Snapshot() const {
  std::set<DisplayMapKey> keys;
  for (const auto& [chunk, cells] : frozen_) keys.insert(chunk);
  for (const auto& [timestamp, frame] : active_)
    for (const auto& [chunk, cells] : frame) keys.insert(chunk);
  for (const auto& [id, frame] : submaps_)
    for (const auto& [chunk, cells] : frame) keys.insert(chunk);
  PointCloud::PclCloud out;
  out.header.frame_id = "enu";
  for (const auto& chunk : keys) out += *Cloud(CellsAt(chunk));
  return out;
}
void DisplayMap::Clear() {
  for (const auto& [chunk, cells] : frozen_) dirty_.insert(chunk);
  for (const auto& [timestamp, frame] : active_)
    for (const auto& [chunk, cells] : frame) dirty_.insert(chunk);
  for (const auto& [id, frame] : submaps_)
    for (const auto& [chunk, cells] : frame) dirty_.insert(chunk);
  frozen_.clear();
  active_.clear();
  submaps_.clear();
  committed_before_ = 0;
}
DisplayMapChunks DisplayMap::Split(const PointCloud::PclCloud& cloud,
                                   double size) {
  DisplayMap map(size);
  DisplayMapChunks chunks;
  for (const auto& [chunk, cells] : map.MakeFrame(cloud))
    chunks.emplace(chunk, Cloud(cells));
  return chunks;
}
}  // namespace SLAM::Localization
