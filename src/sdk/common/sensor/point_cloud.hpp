#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdint>
#include <vector>

namespace SLAM::Localization {
struct PointCloud {
  using PointType = pcl::PointXYZI;
  using PclCloud = pcl::PointCloud<PointType>;

  uint64_t meas_ts_ns = 0;
  uint64_t recv_ts_ns = 0;
  bool has_intensity = false;
  bool has_point_time = false;
  // 点坐标保留在采样时刻的雷达坐标系中，可视化时应用 lidar_to_imu 外参。
  PclCloud cloud;
  // 与 PCL 点逐项对应的时间侧数组，单位为相对 meas_ts_ns 的有符号秒数。
  // 选择、重排或删除点时同步处理该数组，后续去畸变仍使用真实采样时间。
  std::vector<double> point_time_offsets_s;

  bool IsValid() const {
    if (meas_ts_ns > uint64_t(INT64_MAX) || cloud.empty() ||
        uint64_t(cloud.width) * cloud.height != cloud.size() ||
        (has_point_time ? point_time_offsets_s.size() != cloud.size()
                        : !point_time_offsets_s.empty()))
      return false;
    for (const auto& point : cloud)
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z) || !std::isfinite(point.intensity))
        return false;
    for (double offset : point_time_offsets_s)
      if (!std::isfinite(offset)) return false;
    return true;
  }
};
}  // 命名空间 SLAM::Localization
