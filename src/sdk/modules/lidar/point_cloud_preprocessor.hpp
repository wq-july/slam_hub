#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

#include "common/config/config.hpp"
#include "common/sensor/point_cloud.hpp"

namespace SLAM::Localization {

// 点云预处理：入队前按需降采样，再按图像时间戳重新组帧。
// 不执行配准或去畸变；两路输入由调用方串行访问，SDK 系统层已负责加锁。
class PointCloudPreprocessor {
 public:
  using Options = PointCloudPreprocessConfig;

  explicit PointCloudPreprocessor(const Options& options);

  // 图像时间应递增；迟到图像不会改变已经输出的窗口。
  bool PushImageTimestamp(uint64_t timestamp_ns);
  // 保留 PCL 原始点类型。消息可在时间裕量内交叠，消息内部可无序。
  // 降采样保留原始点及其时间，不使用多个采样时刻的坐标质心。
  bool PushPointCloud(PointCloud point_cloud, bool preserve_points = false);

  // 任一路输入后均可取出就绪结果。有时间信息时输出不交叠的 [起点, 终点) 窗口。
  // 窗口参考时刻为终点，PCL 时间戳使用微秒，逐点时间偏移相对该终点重新计算。
  // 关闭组帧或缺少逐点时间时，直接输出经过可选降采样的原始帧。
  std::optional<PointCloud> Pop();
  void Reset();

 private:
  struct Chunk {
    PointCloud point_cloud;
    uint64_t begin_ns = 0;  // 原始帧的最早采样时刻，不受降采样影响。
    std::vector<uint64_t> times;
    std::vector<size_t> order;  // 无序输入的时间顺序到原始 PCL 下标的映射。
    size_t next = 0;
  };

  void Downsample(PointCloud& point_cloud) const;
  std::optional<uint64_t> SelectEnd() const;
  void DiscardBefore(uint64_t timestamp_ns);
  void ResetWindow();

  Options options_;
  std::deque<uint64_t> image_times_;
  std::deque<Chunk> clouds_;
  std::deque<PointCloud> ready_clouds_;  // 不组帧时的就绪结果。
  std::optional<uint64_t> begin_ns_;
  std::optional<uint64_t> last_image_ns_;
  std::optional<uint64_t> last_input_end_ns_;
  uint64_t covered_until_ns_ = 0;
  size_t buffered_points_ = 0;
};

}  // 命名空间 SLAM::Localization
