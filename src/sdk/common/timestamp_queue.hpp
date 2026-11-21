#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

namespace SLAM::Localization {

// 按纳秒时间戳排序的线程安全队列，默认启用容量上限。
template <typename T>
class TimestampQueue {
 public:
  // 同时间戳按优先级降序排列，优先级相同或未指定时保持入队顺序。
  using Priority = double (*)(const T&);
  explicit TimestampQueue(std::size_t max_size, Priority priority = nullptr)
      : max_size_(max_size), priority_(priority) {
    if (max_size == 0)
      throw std::invalid_argument("Queue capacity must be positive");
  }

  // 启用容量上限时，队列满则淘汰队首。返回新条目是否仍在队列中。
  bool Push(std::uint64_t timestamp_ns, T value) {
    std::lock_guard<std::mutex> lock(mutex_);
    typename std::multimap<std::uint64_t, T>::iterator inserted;
    if (priority_) {
      const auto [first, last] = queue_.equal_range(timestamp_ns);
      const double rank = priority_(value);
      const auto position = std::find_if(first, last, [&](const auto& entry) {
        return priority_(entry.second) < rank;
      });
      inserted = queue_.emplace_hint(position, timestamp_ns, std::move(value));
    } else {
      inserted = queue_.emplace(timestamp_ns, std::move(value));
    }
    if (!eviction_enabled_ || queue_.size() <= max_size_) return true;
    const bool retained = inserted != queue_.begin();
    queue_.erase(queue_.begin());
    return retained;
  }

  void SetEvictionEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    eviction_enabled_ = enabled;
  }

  std::optional<std::uint64_t> FrontTimestamp() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty()) return std::nullopt;
    return queue_.begin()->first;
  }

  std::optional<T> Pop() {
    return PopIf([](std::uint64_t) { return true; });
  }

  // 在同一把锁内检查队首时间并出队；谓词不得再次访问本队列。
  template <typename Predicate>
  std::optional<T> PopIf(Predicate ready) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto first = queue_.begin();
    if (first == queue_.end() || !ready(first->first)) return std::nullopt;
    T value = std::move(first->second);
    queue_.erase(first);
    return value;
  }

  std::size_t Size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

 private:
  const std::size_t max_size_;
  const Priority priority_;
  mutable std::mutex mutex_;
  bool eviction_enabled_ = true;
  std::multimap<std::uint64_t, T> queue_;
};

}  // namespace SLAM::Localization
