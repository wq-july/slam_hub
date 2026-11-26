#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace SLAM::Localization {

enum class TimeRange { kInside, kBracketed };

namespace detail {
template <typename T, template <typename...> class Container>
struct TimeBufferStorage;

template <typename T>
struct TimeBufferStorage<T, std::deque> {
  using Type = std::deque<std::pair<uint64_t, T>>;
  static constexpr bool kAppendOnly = true;
};

template <typename T>
struct TimeBufferStorage<T, std::multimap> {
  using Type = std::multimap<uint64_t, T>;
  static constexpr bool kAppendOnly = false;
};
}  // namespace detail

// deque 接收严格递增的时间戳，multimap 接收乱序及同刻数据。
// 查询返回快照，迭代器只在容器内部持锁使用。
template <typename T, template <typename...> class Container>
class TimeBuffer {
 public:
  using Priority = double (*)(const T&);
  struct Neighbors {
    std::optional<T> before;
    std::optional<T> at_or_after;
  };

  explicit TimeBuffer(std::size_t capacity, Priority priority = nullptr)
      : capacity_(capacity), priority_(priority) {
    if (capacity == 0)
      throw std::invalid_argument("Time buffer capacity must be positive");
    if (kAppendOnly && priority_)
      throw std::invalid_argument("Timestamp priority requires multimap");
  }

  // 同刻优先级从高到低，相同优先级按到达顺序排列。
  // 返回新条目是否被接收且仍留在容器中。
  bool Push(uint64_t time, T value) {
    std::lock_guard<std::mutex> lock(mutex_);
    bool inserted_first = entries_.empty();
    if constexpr (kAppendOnly) {
      if (!entries_.empty() && time <= entries_.back().first) return false;
      entries_.emplace_back(time, std::move(value));
    } else {
      auto position = entries_.upper_bound(time);
      if (priority_) {
        const double rank = priority_(value);
        position = std::find_if(
            entries_.lower_bound(time), position,
            [&](const auto& entry) { return priority_(entry.second) < rank; });
      }
      const auto inserted =
          entries_.emplace_hint(position, time, std::move(value));
      inserted_first = inserted == entries_.begin();
    }
    if (!eviction_enabled_ || entries_.size() <= capacity_) return true;
    RemoveFirst();
    return !inserted_first;
  }

  std::optional<T> Pop() {
    return PopIf([](uint64_t) { return true; });
  }

  // 判断与出队共用一次加锁，谓词只读取队首时间。
  template <typename Predicate>
  std::optional<T> PopIf(Predicate ready) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (entries_.empty() || !ready(entries_.begin()->first)) return {};
    T value = std::move(entries_.begin()->second);
    RemoveFirst();
    return value;
  }

  std::optional<uint64_t> OldestTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (entries_.empty()) return {};
    return entries_.begin()->first;
  }

  std::optional<uint64_t> LatestTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (entries_.empty()) return {};
    return entries_.rbegin()->first;
  }

  // 左侧严格早于给定时间，右侧是同刻的第一条或其后的第一条。
  Neighbors Bracket(uint64_t time) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto right = LowerBound(time);
    Neighbors result;
    if (right != entries_.begin()) result.before = std::prev(right)->second;
    if (right != entries_.end()) result.at_or_after = right->second;
    return result;
  }

  std::vector<T> After(uint64_t time) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return Copy(UpperBound(time), entries_.end());
  }

  // 两端均包含同刻数据。插值模式仅在缺少同刻数据时多取一条相邻样本。
  std::vector<T> Range(uint64_t begin, uint64_t end,
                       TimeRange mode = TimeRange::kInside) const {
    if (end < begin) return {};
    std::lock_guard<std::mutex> lock(mutex_);
    auto first = LowerBound(begin);
    auto last = UpperBound(end);
    if (mode == TimeRange::kBracketed) {
      if (first != entries_.begin() &&
          (first == entries_.end() || first->first > begin))
        --first;
      if (last != entries_.end() &&
          (last == entries_.begin() || std::prev(last)->first < end))
        ++last;
    }
    return Copy(first, last);
  }

  // 取左侧至多 before 条，以及同刻或之后的第一条。
  std::vector<T> Around(uint64_t time, std::size_t before) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto right = LowerBound(time);
    auto first = right;
    if constexpr (kAppendOnly) {
      first -= std::min<std::size_t>(before, first - entries_.begin());
    } else {
      for (; before > 0 && first != entries_.begin(); --before) --first;
    }
    return Copy(first, right == entries_.end() ? right : std::next(right));
  }

  void SetEvictionEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    eviction_enabled_ = enabled;
  }

  void Clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    entries_.clear();
  }

  std::size_t Size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return entries_.size();
  }

 private:
  using Storage = detail::TimeBufferStorage<T, Container>;
  using Entries = typename Storage::Type;
  using Iterator = typename Entries::const_iterator;
  static constexpr bool kAppendOnly = Storage::kAppendOnly;

  Iterator LowerBound(uint64_t time) const {
    if constexpr (kAppendOnly) {
      return std::lower_bound(
          entries_.begin(), entries_.end(), time,
          [](const auto& entry, uint64_t t) { return entry.first < t; });
    } else {
      return entries_.lower_bound(time);
    }
  }

  Iterator UpperBound(uint64_t time) const {
    if constexpr (kAppendOnly) {
      return std::upper_bound(
          entries_.begin(), entries_.end(), time,
          [](uint64_t t, const auto& entry) { return t < entry.first; });
    } else {
      return entries_.upper_bound(time);
    }
  }

  static std::vector<T> Copy(Iterator first, Iterator last) {
    std::vector<T> result;
    if constexpr (kAppendOnly) result.reserve(last - first);
    for (; first != last; ++first) result.push_back(first->second);
    return result;
  }

  void RemoveFirst() {
    if constexpr (kAppendOnly)
      entries_.pop_front();
    else
      entries_.erase(entries_.begin());
  }

  const std::size_t capacity_;
  const Priority priority_;
  mutable std::mutex mutex_;
  bool eviction_enabled_ = true;
  Entries entries_;
};

}  // namespace SLAM::Localization
