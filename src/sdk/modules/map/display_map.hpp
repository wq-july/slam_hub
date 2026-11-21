#pragma once

#include <array>
#include <map>
#include <memory>
#include <set>

#include "common/sensor/point_cloud.hpp"
#include "modules/map/submap_manager.hpp"

namespace SLAM::Localization {
using DisplayMapKey = std::array<int64_t, 3>;
using DisplayMapChunks =
    std::map<DisplayMapKey, std::shared_ptr<const PointCloud::PclCloud>>;

// 显示专用全局地图，不参与匹配和滤波。历史区域不随局部地图裁剪。
// 回放窗口内保留逐帧贡献以便替换；窗口外合并为每体素一个点。
class DisplayMap {
 public:
  explicit DisplayMap(double voxel_size_m);
  void SetFrame(uint64_t timestamp, const PointCloud::PclCloud& local_cloud);
  // 子图贡献可在任意时刻整体替换，不受滤波回放窗口的提交边界限制。
  void SetSubmap(const SubmapUpdate& submap);
  void CommitBefore(uint64_t timestamp);
  DisplayMapChunks TakeChanges();
  bool HasChanges() const { return !dirty_.empty(); }
  PointCloud::PclCloud Snapshot() const;
  void Clear();
  static DisplayMapChunks Split(const PointCloud::PclCloud& cloud,
                                double voxel_size_m);

 private:
  using Cells = std::map<DisplayMapKey, PointCloud::PointType>;
  using Frame = std::map<DisplayMapKey, Cells>;
  Frame MakeFrame(const PointCloud::PclCloud& cloud) const;
  Cells CellsAt(const DisplayMapKey& chunk) const;
  double voxel_size_m_;
  uint64_t committed_before_ = 0;
  std::map<uint64_t, Frame> active_;
  Frame frozen_;
  std::map<uint64_t, Frame> submaps_;
  std::set<DisplayMapKey> dirty_;
};
}  // namespace SLAM::Localization
