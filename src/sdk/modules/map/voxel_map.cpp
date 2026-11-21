#include "modules/map/voxel_map.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace SLAM::Localization {
namespace {
struct VoxelKey {
  std::array<int64_t, 3> index{};
  bool operator==(const VoxelKey& other) const { return index == other.index; }
};

struct VoxelHash {
  std::size_t operator()(const VoxelKey& key) const {
    uint64_t hash = 0;
    for (int64_t coordinate : key.index) {
      uint64_t value = static_cast<uint64_t>(coordinate);
      value = (value ^ (value >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
      value = (value ^ (value >> 27)) * UINT64_C(0x94d049bb133111eb);
      hash ^= (value ^ (value >> 31)) + UINT64_C(0x9e3779b97f4a7c15) +
              (hash << 6) + (hash >> 2);
    }
    return static_cast<std::size_t>(hash);
  }
};

bool MakeKey(const Eigen::Vector3d& position, double size, VoxelKey& key) {
  if (!position.allFinite()) return false;
  for (int axis = 0; axis < 3; ++axis) {
    const long double index =
        std::floor(static_cast<long double>(position[axis]) / size);
    // 上界使用 2^63（不包含），避免 INT64_MAX 转浮点的舍入问题。
    if (!(index >= -std::ldexp(1.0L, 63) && index < std::ldexp(1.0L, 63)))
      return false;
    key.index[axis] = static_cast<int64_t>(index);
  }
  return true;
}

bool Better(const MapNeighbor& a, const MapNeighbor& b) {
  return a.squared_distance < b.squared_distance ||
         (a.squared_distance == b.squared_distance && a.point.id < b.point.id);
}

struct NeighborLess {
  bool operator()(const MapNeighbor& a, const MapNeighbor& b) const {
    return Better(a, b);
  }
};

struct Node {
  Eigen::Vector3d min;
  Eigen::Vector3d max;
  std::vector<uint64_t> ids;
  std::array<std::unique_ptr<Node>, 8> children;
  bool split = false;
  std::size_t count = 0;

  Node(const Eigen::Vector3d& lower, const Eigen::Vector3d& upper)
      : min(lower), max(upper) {}

  Eigen::Vector3d Center() const { return min + (max - min) * 0.5; }

  double SquaredDistance(const Eigen::Vector3d& position) const {
    const Eigen::Vector3d delta =
        (min - position).cwiseMax(position - max).cwiseMax(0.0);
    return delta.squaredNorm();
  }
};
}  // namespace

bool VoxelMapOptions::IsValid() const {
  return std::isfinite(voxel_size_m) && voxel_size_m >= 0.001 &&
         voxel_size_m <= 1000 && max_depth <= 16 && split_threshold > 0 &&
         max_points_per_leaf > 0 &&
         max_points_per_voxel >= max_points_per_leaf && covariance.IsValid() &&
         covariance_neighbors >= covariance.min_points &&
         std::isfinite(covariance_radius_m) && covariance_radius_m > 0;
}

struct VoxelMap::Impl {
  explicit Impl(const VoxelMapOptions& settings) : options(settings) {}
  VoxelMapOptions options;
  uint64_t next_id = 1;
  uint64_t revision = 0;
  // 点只保存一份；树节点通过 ID 索引，分裂与哈希扩容不改变点身份。
  std::unordered_map<uint64_t, MapPoint> points;
  std::unordered_map<VoxelKey, std::unique_ptr<Node>, VoxelHash> roots;

  bool InsertChild(Node& node, uint64_t id, unsigned depth) {
    const auto center = node.Center();
    const auto& point = points.at(id).position;
    unsigned child = 0;
    Eigen::Vector3d lower = node.min, upper = node.max;
    for (int axis = 0; axis < 3; ++axis) {
      if (point[axis] >= center[axis]) {
        child |= 1u << axis;
        lower[axis] = center[axis];
      } else {
        upper[axis] = center[axis];
      }
    }
    if (!node.children[child])
      node.children[child] = std::make_unique<Node>(lower, upper);
    return InsertNode(*node.children[child], id, depth + 1);
  }

  bool InsertNode(Node& node, uint64_t id, unsigned depth) {
    if (node.split) {
      const bool inserted = InsertChild(node, id, depth);
      if (inserted) ++node.count;
      return inserted;
    }
    const auto threshold =
        std::min(options.split_threshold, options.max_points_per_leaf);
    if (depth < options.max_depth && node.ids.size() >= threshold) {
      node.split = true;
      for (uint64_t existing : node.ids) InsertChild(node, existing, depth);
      std::vector<uint64_t>().swap(node.ids);
      return InsertNode(node, id, depth);
    }
    if (node.ids.size() >= options.max_points_per_leaf) return false;
    node.ids.push_back(id);
    ++node.count;
    return true;
  }

  using Candidates =
      std::priority_queue<MapNeighbor, std::vector<MapNeighbor>, NeighborLess>;

  void Search(const Node& node, const Eigen::Vector3d& position, std::size_t k,
              double radius_squared, Candidates& candidates) const {
    const double limit =
        candidates.size() == k
            ? std::min(radius_squared, candidates.top().squared_distance)
            : radius_squared;
    if (node.SquaredDistance(position) > limit) return;
    if (!node.split) {
      for (uint64_t id : node.ids) {
        const MapPoint& point = points.at(id);
        MapNeighbor neighbor{point, (point.position - position).squaredNorm()};
        if (neighbor.squared_distance > radius_squared) continue;
        if (candidates.size() < k) {
          candidates.push(neighbor);
        } else if (Better(neighbor, candidates.top())) {
          candidates.pop();
          candidates.push(neighbor);
        }
      }
      return;
    }
    // 优先访问近节点，尽早用第 K 个候选收紧剪枝范围。
    std::array<std::pair<double, const Node*>, 8> ordered;
    std::size_t count = 0;
    for (const auto& child : node.children)
      if (child)
        ordered[count++] = {child->SquaredDistance(position), child.get()};
    // 最多八个子节点，插入排序不需要额外分配。
    for (std::size_t i = 1; i < count; ++i) {
      const auto entry = ordered[i];
      std::size_t j = i;
      while (j > 0 && entry.first < ordered[j - 1].first) {
        ordered[j] = ordered[j - 1];
        --j;
      }
      ordered[j] = entry;
    }
    for (std::size_t i = 0; i < count; ++i)
      Search(*ordered[i].second, position, k, radius_squared, candidates);
  }

  bool CropNode(Node& node, const Eigen::Vector3d& min,
                const Eigen::Vector3d& max) {
    if (!node.split) {
      auto end =
          std::remove_if(node.ids.begin(), node.ids.end(), [&](uint64_t id) {
            const auto& p = points.at(id).position;
            if ((p.array() >= min.array()).all() &&
                (p.array() <= max.array()).all())
              return false;
            points.erase(id);
            return true;
          });
      node.ids.erase(end, node.ids.end());
      node.count = node.ids.size();
      return node.ids.empty();
    }
    bool empty = true;
    node.count = 0;
    for (auto& child : node.children) {
      if (child && CropNode(*child, min, max)) child.reset();
      empty = empty && !child;
      if (child) node.count += child->count;
    }
    return empty;
  }
};

VoxelMap::VoxelMap(const VoxelMapOptions& options) {
  if (!options.IsValid())
    throw std::invalid_argument("Invalid voxel map options");
  impl_ = std::make_unique<Impl>(options);
}
VoxelMap::~VoxelMap() = default;

std::size_t VoxelMap::Insert(const PointCloud::PclCloud& world_cloud) {
  std::size_t inserted = 0;
  for (const auto& input : world_cloud) {
    VoxelKey key;
    const Eigen::Vector3d position(input.x, input.y, input.z);
    if (!std::isfinite(input.intensity) ||
        !MakeKey(position, impl_->options.voxel_size_m, key))
      continue;
    if (impl_->next_id == std::numeric_limits<uint64_t>::max())
      throw std::overflow_error("Map point IDs exhausted");
    auto& root = impl_->roots[key];
    if (!root) {
      Eigen::Vector3d lower, upper;
      for (int axis = 0; axis < 3; ++axis) {
        // 向外扩一个浮点单位，保证边界舍入不会误剪枝。
        const long double index = key.index[axis];
        lower[axis] = std::nextafter(
            static_cast<double>(index * impl_->options.voxel_size_m),
            -std::numeric_limits<double>::infinity());
        upper[axis] = std::nextafter(
            static_cast<double>((index + 1) * impl_->options.voxel_size_m),
            std::numeric_limits<double>::infinity());
      }
      root = std::make_unique<Node>(lower, upper);
    }
    const uint64_t id = impl_->next_id++;
    if (root->count >= impl_->options.max_points_per_voxel) continue;
    impl_->points.emplace(id, MapPoint{id, position, input.intensity});
    if (!impl_->InsertNode(*root, id, 0)) {
      impl_->points.erase(id);
      continue;
    }
    ++inserted;
  }
  if (inserted) ++impl_->revision;
  return inserted;
}

std::vector<MapNeighbor> VoxelMap::NearestK(const Eigen::Vector3d& position,
                                            std::size_t k,
                                            double radius_m) const {
  std::vector<MapNeighbor> result;
  const double radius_squared = radius_m * radius_m;
  if (!position.allFinite() || k == 0 || !std::isfinite(radius_m) ||
      radius_m < 0 || !std::isfinite(radius_squared) || Empty())
    return result;
  Impl::Candidates candidates;
  VoxelKey lower, upper;
  Eigen::Vector3d search_min, search_max;
  for (int axis = 0; axis < 3; ++axis) {
    search_min[axis] = std::nextafter(position[axis] - radius_m,
                                      -std::numeric_limits<double>::infinity());
    search_max[axis] = std::nextafter(position[axis] + radius_m,
                                      std::numeric_limits<double>::infinity());
  }
  bool enumerate = MakeKey(search_min, impl_->options.voxel_size_m, lower) &&
                   MakeKey(search_max, impl_->options.voxel_size_m, upper);
  long double cells = 1;
  if (enumerate) {
    for (int axis = 0; axis < 3; ++axis)
      cells *=
          static_cast<long double>(upper.index[axis]) - lower.index[axis] + 1;
    enumerate = cells <= static_cast<long double>(impl_->roots.size());
  }
  if (enumerate) {
    // 使用包含终点的循环，避免 INT64_MAX 上再递增造成溢出。
    VoxelKey key;
    for (key.index[0] = lower.index[0];; ++key.index[0]) {
      for (key.index[1] = lower.index[1];; ++key.index[1]) {
        for (key.index[2] = lower.index[2];; ++key.index[2]) {
          auto it = impl_->roots.find(key);
          if (it != impl_->roots.end())
            impl_->Search(*it->second, position, k, radius_squared, candidates);
          if (key.index[2] == upper.index[2]) break;
        }
        if (key.index[1] == upper.index[1]) break;
      }
      if (key.index[0] == upper.index[0]) break;
    }
  } else {
    for (const auto& entry : impl_->roots)
      impl_->Search(*entry.second, position, k, radius_squared, candidates);
  }
  result.resize(candidates.size());
  for (std::size_t i = result.size(); i > 0; --i) {
    result[i - 1] = candidates.top();
    candidates.pop();
  }
  return result;
}

std::optional<NeighborhoodCovariance> VoxelMap::EstimateCovariance(
    uint64_t id) const {
  const auto it = impl_->points.find(id);
  if (it == impl_->points.end()) return std::nullopt;
  const auto neighbors =
      NearestK(it->second.position, impl_->options.covariance_neighbors,
               impl_->options.covariance_radius_m);
  std::vector<Eigen::Vector3d> positions;
  positions.reserve(neighbors.size());
  for (const auto& neighbor : neighbors)
    positions.push_back(neighbor.point.position);
  // 重复坐标可能使较大的 ID 在距离排序时落到 K 个候选之外。
  // 此时替换一个等距离的重复点，保证邻域包含查询点自身。
  if (!positions.empty() && std::none_of(neighbors.begin(), neighbors.end(),
                                         [id](const auto& neighbor) {
                                           return neighbor.point.id == id;
                                         }))
    positions.back() = it->second.position;
  return EstimateNeighborhoodCovariance(positions, impl_->options.covariance);
}

bool VoxelMap::Crop(const Eigen::Vector3d& min, const Eigen::Vector3d& max) {
  if (!min.allFinite() || !max.allFinite() || (min.array() > max.array()).any())
    return false;
  const auto previous_size = Size();
  for (auto it = impl_->roots.begin(); it != impl_->roots.end();) {
    if (impl_->CropNode(*it->second, min, max))
      it = impl_->roots.erase(it);
    else
      ++it;
  }
  if (Size() != previous_size) ++impl_->revision;
  return true;
}

void VoxelMap::Clear() {
  if (!Empty()) ++impl_->revision;
  impl_->roots.clear();
  impl_->points.clear();
}

std::size_t VoxelMap::Size() const { return impl_->points.size(); }
uint64_t VoxelMap::revision() const { return impl_->revision; }
PointCloud::PclCloud VoxelMap::Snapshot() const {
  std::vector<const MapPoint*> ordered;
  ordered.reserve(Size());
  for (const auto& entry : impl_->points) ordered.push_back(&entry.second);
  std::sort(ordered.begin(), ordered.end(),
            [](auto a, auto b) { return a->id < b->id; });
  PointCloud::PclCloud cloud;
  cloud.reserve(ordered.size());
  for (const auto* p : ordered)
    cloud.push_back(PointCloud::PointType(p->position.x(), p->position.y(),
                                          p->position.z(), p->intensity));
  return cloud;
}

}  // namespace SLAM::Localization
