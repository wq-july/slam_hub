#pragma once

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>

namespace SLAM {
namespace Localization {

class ThreadBase {
 public:
  enum class WaitResult { kReady, kTimeout, kStopped };

  ThreadBase() = default;
  // 派生类必须在其成员析构前请求结束并 join 工作线程。
  virtual ~ThreadBase() = default;

  void RequestFinish() {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      finish_req_ = true;
    }
    state_changed_.notify_all();
  }

  bool IsFinished() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return is_finished_;
  }

  void RequestPause() {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (finish_req_ || is_finished_) return;
      pause_req_ = true;
    }
    state_changed_.notify_all();
  }

  // 管理线程解除请求；is_paused_ 由工作线程确认恢复时更新。
  void ReleasePause() {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      pause_req_ = false;
    }
    state_changed_.notify_all();
  }

  bool IsPaused() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return is_paused_;
  }

  // 管理线程等待暂停确认。默认无限等待，停止请求优先于暂停确认。
   WaitResult WaitPaused(
      std::chrono::milliseconds timeout = std::chrono::milliseconds::max()) {
    std::unique_lock<std::mutex> lock(state_mutex_);
    const auto ready = [this] {
      return is_paused_ || finish_req_ || is_finished_;
    };
    if (timeout == std::chrono::milliseconds::max()) {
      state_changed_.wait(lock, ready);
    } else if (!state_changed_.wait_for(lock, timeout, ready)) {
      return WaitResult::kTimeout;
    }
    return finish_req_ || is_finished_ ? WaitResult::kStopped
                                       : WaitResult::kReady;
  }

  // 工作线程等待恢复或停止，并确认离开暂停状态；超时则保持暂停。
   WaitResult WaitReleasePaused(
      std::chrono::milliseconds timeout = std::chrono::milliseconds::max()) {
    std::unique_lock<std::mutex> lock(state_mutex_);
    const auto ready = [this] {
      return !pause_req_ || finish_req_ || is_finished_;
    };
    if (timeout == std::chrono::milliseconds::max()) {
      state_changed_.wait(lock, ready);
    } else if (!state_changed_.wait_for(lock, timeout, ready)) {
      return WaitResult::kTimeout;
    }
    is_paused_ = false;
    return finish_req_ || is_finished_ ? WaitResult::kStopped
                                       : WaitResult::kReady;
  }

 protected:
  bool CheckFinishRequest() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return finish_req_ || is_finished_;
  }

  // 工作线程退出前确认结束，并解除所有等待。
  void SetFinish() {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      is_finished_ = true;
      is_paused_ = false;
      pause_req_ = false;
    }
    state_changed_.notify_all();
  }

  bool CheckPauseRequest() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return pause_req_ && !finish_req_ && !is_finished_;
  }

  // 工作线程到达安全暂停点后确认；请求已撤销或正在结束时不再进入暂停。
  void SetPause() {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!pause_req_ || finish_req_ || is_finished_) return;
      is_paused_ = true;
    }
    state_changed_.notify_all();
  }

  std::unique_ptr<std::thread> thread_;

 private:
  // 标志读写与条件等待使用同一把锁，避免检查条件与进入等待之间丢失通知。
  mutable std::mutex state_mutex_;
  std::condition_variable state_changed_;
  bool pause_req_ = false;
  bool is_paused_ = false;
  bool finish_req_ = false;
  bool is_finished_ = false;
};

}  // namespace Localization
}  // namespace SLAM
