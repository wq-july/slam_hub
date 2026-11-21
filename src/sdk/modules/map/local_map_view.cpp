#include "modules/map/local_map_view.hpp"

#include <algorithm>

namespace SLAM::Localization {

std::vector<LocalMapNeighbor> LocalMapView::NearestK(
    const Eigen::Vector3d& position, size_t k, double radius) const {
  std::vector<LocalMapNeighbor> candidates;
  for (const auto& submap : submaps) {
    const Eigen::Vector3d query = submap.enu_from_submap.inverse() * position;
    if ((submap.min - query)
            .cwiseMax(query - submap.max)
            .cwiseMax(0.)
            .squaredNorm() > radius * radius)
      continue;
    for (auto point : submap.index->NearestK(query, k, radius)) {
      point.point.position = submap.enu_from_submap * point.point.position;
      candidates.push_back({submap.id, std::move(point)});
    }
  }
  const auto end = candidates.begin() + std::min(k, candidates.size());
  std::partial_sort(
      candidates.begin(), end, candidates.end(),
      [](const auto& a, const auto& b) {
        if (a.neighbor.squared_distance != b.neighbor.squared_distance)
          return a.neighbor.squared_distance < b.neighbor.squared_distance;
        if (a.submap_id != b.submap_id) return a.submap_id < b.submap_id;
        return a.neighbor.point.id < b.neighbor.point.id;
      });
  candidates.erase(end, candidates.end());
  return candidates;
}

std::optional<NeighborhoodCovariance> LocalMapView::EstimateCovariance(
    const Eigen::Vector3d& position) const {
  std::vector<Eigen::Vector3d> positions;
  for (const auto& candidate : NearestK(position, options.covariance_neighbors,
                                        options.covariance_radius_m))
    positions.push_back(candidate.neighbor.point.position);
  return EstimateNeighborhoodCovariance(positions, options.covariance);
}

}  // namespace SLAM::Localization
