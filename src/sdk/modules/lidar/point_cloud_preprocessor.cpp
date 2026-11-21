#include "modules/lidar/point_cloud_preprocessor.hpp"

#include <pcl/common/common.h>
#include <pcl/filters/uniform_sampling.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace SLAM::Localization {
namespace {
constexpr uint64_t kMaxTime = uint64_t(INT64_MAX);

std::optional<uint64_t> PointTime(uint64_t base, double offset_s) {
  // 先对较小的相对时间取整，再与整数纪元时间相加，避免丢失纳秒精度。
  const long double delta =
      std::round(static_cast<long double>(offset_s) * 1e9L);
  const long double time = static_cast<long double>(base) + delta;
  if (!std::isfinite(time) || time < 0 || time > kMaxTime) return std::nullopt;
  return static_cast<uint64_t>(time);
}

bool SamplingGridFits(const PointCloud::PclCloud& cloud, double voxel_size) {
  // PCL 均匀采样使用 32 位体素下标；超出范围时保留原始帧，避免索引溢出。
  Eigen::Vector4f low, high;
  pcl::getMinMax3D(cloud, low, high);
  const float inverse = 1.0f / static_cast<float>(voxel_size);
  double cells = 1;
  for (int axis = 0; axis < 3; ++axis) {
    const double begin = std::floor(low[axis] * inverse);
    const double end = std::floor(high[axis] * inverse);
    const double span = end - begin + 1;
    if (!std::isfinite(begin) || !std::isfinite(end) || begin < INT32_MIN ||
        end > INT32_MAX || span > INT32_MAX || cells > INT32_MAX / span)
      return false;
    cells *= span;
  }
  return true;
}
}  // 匿名命名空间

PointCloudPreprocessor::PointCloudPreprocessor(const Options& options)
    : options_(options) {
  if (!options_.IsValid()) throw std::invalid_argument("无效的点云预处理参数");
}

void PointCloudPreprocessor::Downsample(PointCloud& point_cloud) const {
  if (options_.voxel_size_m == 0 || point_cloud.cloud.size() < 2 ||
      point_cloud.cloud.size() > size_t(INT32_MAX) ||
      !SamplingGridFits(point_cloud.cloud, options_.voxel_size_m))
    return;

  // 过滤器同步读取输入，使用非拥有指针，避免 makeShared() 复制整帧点云。
  PointCloud::PclCloud::ConstPtr input(&point_cloud.cloud,
                                       [](const PointCloud::PclCloud*) {});
  pcl::UniformSampling<PointCloud::PointType> filter(true);
  filter.setInputCloud(input);
  filter.setRadiusSearch(options_.voxel_size_m);
  PointCloud::PclCloud sampled;
  filter.filter(sampled);
  const auto removed = filter.getRemovedIndices();
  if (removed->empty()) return;

  // PCL 输出的体素遍历顺序没有时间保证，因此通过删除下标在原数组中就地压缩。
  // 这样坐标、强度和逐点时间仍来自同一个真实采样点，并保留原始点序。
  std::vector<uint8_t> keep(point_cloud.cloud.size(), 1);
  for (int index : *removed) keep[size_t(index)] = 0;
  size_t write = 0;
  for (size_t read = 0; read < keep.size(); ++read) {
    if (!keep[read]) continue;
    if (write != read) {
      point_cloud.cloud[write] = point_cloud.cloud[read];
      if (point_cloud.has_point_time)
        point_cloud.point_time_offsets_s[write] =
            point_cloud.point_time_offsets_s[read];
    }
    ++write;
  }
  point_cloud.cloud.resize(write);
  point_cloud.cloud.width = uint32_t(write);
  point_cloud.cloud.height = 1;
  if (point_cloud.has_point_time)
    point_cloud.point_time_offsets_s.resize(write);
}

bool PointCloudPreprocessor::PushImageTimestamp(uint64_t timestamp_ns) {
  if (timestamp_ns > kMaxTime ||
      (last_image_ns_ && timestamp_ns <= *last_image_ns_))
    return false;
  last_image_ns_ = timestamp_ns;
  if (!options_.window_enabled || (begin_ns_ && timestamp_ns <= *begin_ns_))
    return true;
  if (image_times_.size() == options_.max_image_timestamps)
    image_times_.pop_front();
  image_times_.push_back(timestamp_ns);
  return true;
}

bool PointCloudPreprocessor::PushPointCloud(PointCloud point_cloud,
                                            bool preserve_points) {
  if (!point_cloud.IsValid()) return false;
  const bool group = options_.window_enabled && point_cloud.has_point_time;
  uint64_t raw_begin = point_cloud.meas_ts_ns;
  uint64_t raw_end = point_cloud.meas_ts_ns;
  if (point_cloud.has_point_time) {
    // 覆盖范围必须依据降采样前的数据计算，不能用保留点猜测窗口是否收齐。
    const auto bounds =
        std::minmax_element(point_cloud.point_time_offsets_s.begin(),
                            point_cloud.point_time_offsets_s.end());
    const auto first = PointTime(point_cloud.meas_ts_ns, *bounds.first);
    const auto last = PointTime(point_cloud.meas_ts_ns, *bounds.second);
    if (!first || !last) return false;
    raw_begin = *first;
    raw_end = std::max(raw_end, *last);
  }
  if (group && ((!clouds_.empty() &&
                 point_cloud.cloud.header.frame_id !=
                     clouds_.front().point_cloud.cloud.header.frame_id) ||
                (last_input_end_ns_ && (raw_end < *last_input_end_ns_ ||
                                        raw_begin < covered_until_ns_))))
    return false;

  if (!preserve_points) Downsample(point_cloud);
  if (point_cloud.cloud.empty()) return false;
  if (!group) {
    size_t retained = buffered_points_;
    if (options_.window_enabled)
      for (const auto& chunk : clouds_)
        retained -= chunk.times.size() - chunk.next;
    if (point_cloud.cloud.size() > options_.max_buffered_points - retained)
      return false;
    if (options_.window_enabled) ResetWindow();
    buffered_points_ += point_cloud.cloud.size();
    ready_clouds_.push_back(std::move(point_cloud));
    return true;
  }
  if (point_cloud.cloud.size() >
      options_.max_buffered_points - buffered_points_)
    return false;

  Chunk chunk;
  chunk.begin_ns = raw_begin;
  chunk.times.resize(point_cloud.cloud.size());
  for (size_t i = 0; i < chunk.times.size(); ++i)
    chunk.times[i] =
        *PointTime(point_cloud.meas_ts_ns, point_cloud.point_time_offsets_s[i]);
  if (!std::is_sorted(chunk.times.begin(), chunk.times.end())) {
    chunk.order.resize(chunk.times.size());
    std::iota(chunk.order.begin(), chunk.order.end(), size_t{0});
    std::stable_sort(
        chunk.order.begin(), chunk.order.end(),
        [&](size_t a, size_t b) { return chunk.times[a] < chunk.times[b]; });
    std::vector<uint64_t> sorted(chunk.times.size());
    for (size_t i = 0; i < sorted.size(); ++i)
      sorted[i] = chunk.times[chunk.order[i]];
    chunk.times = std::move(sorted);
  }
  last_input_end_ns_ = raw_end;
  covered_until_ns_ = raw_end - std::min(raw_end, options_.reorder_margin_ns);
  buffered_points_ += chunk.times.size();
  chunk.point_cloud = std::move(point_cloud);
  clouds_.push_back(std::move(chunk));
  return true;
}

std::optional<uint64_t> PointCloudPreprocessor::SelectEnd() const {
  if (*begin_ns_ > kMaxTime - options_.max_wait_ns) return std::nullopt;
  const uint64_t target = *begin_ns_ + options_.target_duration_ns;
  const uint64_t deadline = *begin_ns_ + options_.max_wait_ns;
  auto after =
      std::lower_bound(image_times_.begin(), image_times_.end(), target);
  const bool has_after = after != image_times_.end() && *after <= deadline;
  // 向后参考一帧图像，使 100 ms 目标可优先选择 99 ms，而非直接等到 150 ms。
  if (!has_after && covered_until_ns_ < deadline) return std::nullopt;
  std::optional<uint64_t> end;
  if (has_after) end = *after;
  if (after != image_times_.begin()) {
    const uint64_t before = *std::prev(after);
    // 图像中断时，不为距离起点过近的一张图像产生过短点云批次。
    if (before > *begin_ns_ &&
        before - *begin_ns_ >= options_.target_duration_ns / 2 &&
        (!end || target - before <= *end - target))
      end = before;
  }
  return end ? end : std::optional<uint64_t>(target);
}

void PointCloudPreprocessor::DiscardBefore(uint64_t timestamp_ns) {
  for (auto it = clouds_.begin(); it != clouds_.end();) {
    auto& chunk = *it;
    const auto next = std::lower_bound(chunk.times.begin() + chunk.next,
                                       chunk.times.end(), timestamp_ns);
    const size_t count = size_t(next - chunk.times.begin()) - chunk.next;
    chunk.next += count;
    buffered_points_ -= count;
    if (chunk.next == chunk.times.size())
      it = clouds_.erase(it);
    else
      ++it;
  }
}

std::optional<PointCloud> PointCloudPreprocessor::Pop() {
  if (!ready_clouds_.empty()) {
    PointCloud result = std::move(ready_clouds_.front());
    ready_clouds_.pop_front();
    buffered_points_ -= result.cloud.size();
    return result;
  }
  if (!begin_ns_) {
    if (clouds_.empty()) return std::nullopt;
    const uint64_t first = clouds_.front().begin_ns;
    while (!image_times_.empty() && image_times_.front() < first)
      image_times_.pop_front();
    if (!image_times_.empty() && image_times_.front() <= covered_until_ns_) {
      begin_ns_ = image_times_.front();
      image_times_.pop_front();
    } else {
      if (covered_until_ns_ < first ||
          covered_until_ns_ - first < options_.max_wait_ns)
        return std::nullopt;
      begin_ns_ = first;
    }
    DiscardBefore(*begin_ns_);
  }
  while (const auto end = SelectEnd()) {
    if (*end > covered_until_ns_) return std::nullopt;
    PointCloud output;
    output.meas_ts_ns = *end;
    output.has_point_time = true;
    output.has_intensity = true;
    size_t count = 0;
    for (const auto& chunk : clouds_)
      count += size_t(std::lower_bound(chunk.times.begin() + chunk.next,
                                       chunk.times.end(), *end) -
                      (chunk.times.begin() + chunk.next));
    output.cloud.points.reserve(count);
    output.point_time_offsets_s.resize(count);
    size_t write = 0;
    for (auto it = clouds_.begin(); it != clouds_.end();) {
      auto& chunk = *it;
      const size_t stop =
          size_t(std::lower_bound(chunk.times.begin() + chunk.next,
                                  chunk.times.end(), *end) -
                 chunk.times.begin());
      if (stop == chunk.next) {
        ++it;
        continue;
      }
      if (output.cloud.empty()) {
        output.cloud.header = chunk.point_cloud.cloud.header;
        output.cloud.sensor_origin_ = chunk.point_cloud.cloud.sensor_origin_;
        output.cloud.sensor_orientation_ =
            chunk.point_cloud.cloud.sensor_orientation_;
      }
      output.recv_ts_ns =
          std::max(output.recv_ts_ns, chunk.point_cloud.recv_ts_ns);
      output.has_intensity =
          output.has_intensity && chunk.point_cloud.has_intensity;
      if (chunk.order.empty()) {
        // 常见的有序输入整段复制，一次性追加，避免逐点更新 PCL 宽高和检查容量。
        output.cloud.points.insert(
            output.cloud.points.end(),
            chunk.point_cloud.cloud.points.begin() + chunk.next,
            chunk.point_cloud.cloud.points.begin() + stop);
      } else {
        // 无序输入才按索引收集；容量已一次预留，不会逐点重新分配。
        for (size_t i = chunk.next; i < stop; ++i)
          output.cloud.points.push_back(
              chunk.point_cloud.cloud[chunk.order[i]]);
      }
      for (size_t i = chunk.next; i < stop; ++i)
        output.point_time_offsets_s[write++] =
            -double(*end - chunk.times[i]) * 1e-9;
      buffered_points_ -= stop - chunk.next;
      chunk.next = stop;
      if (chunk.next == chunk.times.size())
        it = clouds_.erase(it);
      else
        ++it;
    }
    begin_ns_ = *end;
    while (!image_times_.empty() && image_times_.front() <= *end)
      image_times_.pop_front();
    if (output.cloud.empty()) continue;
    if (!std::is_sorted(output.point_time_offsets_s.begin(),
                        output.point_time_offsets_s.end())) {
      std::vector<size_t> order(output.cloud.size());
      std::iota(order.begin(), order.end(), size_t{0});
      std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return output.point_time_offsets_s[a] < output.point_time_offsets_s[b];
      });
      // 按置换环就地重排点与时间，只需一个点的临时空间，不再复制两套完整数组。
      for (size_t start = 0; start < order.size(); ++start) {
        if (order[start] == start) continue;
        const auto point = output.cloud[start];
        const double offset = output.point_time_offsets_s[start];
        size_t at = start;
        while (order[at] != start) {
          const size_t next = order[at];
          output.cloud[at] = output.cloud[next];
          output.point_time_offsets_s[at] = output.point_time_offsets_s[next];
          order[at] = at;
          at = next;
        }
        output.cloud[at] = point;
        output.point_time_offsets_s[at] = offset;
        order[at] = at;
      }
    }
    output.cloud.width = uint32_t(output.cloud.size());
    output.cloud.height = 1;
    output.cloud.header.stamp = *end / 1000;
    output.cloud.is_dense = true;
    return output;
  }
  return std::nullopt;
}

void PointCloudPreprocessor::ResetWindow() {
  for (const auto& chunk : clouds_)
    buffered_points_ -= chunk.times.size() - chunk.next;
  clouds_.clear();
  image_times_.clear();
  begin_ns_.reset();
  last_image_ns_.reset();
  last_input_end_ns_.reset();
  covered_until_ns_ = 0;
}

void PointCloudPreprocessor::Reset() {
  ResetWindow();
  ready_clouds_.clear();
  buffered_points_ = 0;
}

}  // 命名空间 SLAM::Localization
