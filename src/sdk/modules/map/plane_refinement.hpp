#pragma once

namespace SLAM::Localization {

struct SubmapGraph;

// 在离线位姿图的结果上，用重叠点云共同观测到的平面进一步校正地图。
bool RefineMapPlanes(SubmapGraph& graph, double submap_voxel_size);

}  // namespace SLAM::Localization
