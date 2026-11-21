#include "modules/map/map_worker.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <limits>

#include "modules/imu/preintegration.hpp"
#include "modules/lidar/lidar_processor.hpp"

namespace SLAM::Localization {
namespace {
constexpr size_t kMaxPendingMapTasks = 64;

VoxelMapOptions MapOptions(const LocalizationConfig& config) {
  VoxelMapOptions options;
  options.max_points_per_voxel = config.mapping.max_points_per_voxel;
  options.max_points_per_leaf = config.mapping.max_points_per_leaf;
  return options;
}
}  // namespace

MapWorker::MapWorker(const LocalizationConfig& config)
    : config_(config),
      submaps_(config.mapping),
      thread_(&MapWorker::Run, this) {}

MapWorker::~MapWorker() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  changed_.notify_one();
  thread_.join();
}

uint64_t MapWorker::Begin(bool global, std::vector<MapKeyframe> seeds) {
  std::lock_guard<std::mutex> lock(mutex_);
  ++generation_;
  tasks_.clear();
  view_.reset();
  changes_.clear();
  requested_navigation_.setIdentity();
  tasks_.push_back({generation_, BeginSession{global, std::move(seeds)}});
  changed_.notify_one();
  return generation_;
}

bool MapWorker::Submit(uint64_t generation, MapKeyframe frame) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (generation != generation_ || !frame.frame) return false;
  if (!frame.stationary && view_ && !view_->Empty()) {
    const Eigen::Isometry3d last_pose = requested_navigation_ *
                                        view_->navigation.inverse() *
                                        view_->last_keyframe_pose;
    frame.turning =
        RotationLog(Eigen::Quaterniond(last_pose.linear().transpose() *
                                       frame.pose.linear()))
            .norm() >= config_.mapping.keyframe_angle_rad;
  }
  if (tasks_.size() >= kMaxPendingMapTasks) {
    if (!frame.turning) return false;
    auto replace =
        std::find_if(tasks_.begin(), tasks_.end(), [](const Task& task) {
          const auto* candidate = std::get_if<MapKeyframe>(&task.payload);
          return candidate && !candidate->force && !candidate->turning;
        });
    if (replace == tasks_.end()) return false;
    tasks_.erase(replace);
  }
  tasks_.push_back({generation, std::move(frame)});
  changed_.notify_one();
  return true;
}

void MapWorker::Correct(uint64_t generation,
                        const Eigen::Isometry3d& correction,
                        std::optional<MapGnssFix> fix) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (generation != generation_ || !correction.matrix().allFinite()) return;
  const bool shifted =
      (correction.matrix() - Eigen::Matrix4d::Identity()).norm() >= 1e-9;
  if (!shifted && !fix) return;
  const Eigen::Isometry3d step =
      shifted ? correction : Eigen::Isometry3d::Identity();
  requested_navigation_ = step * requested_navigation_;
  // 合并相邻修正并保留最新的 GNSS 关联，关键帧前后的修正各自排队。
  if (!tasks_.empty()) {
    if (auto* last = std::get_if<Navigation>(&tasks_.back().payload)) {
      last->correction = step * last->correction;
      last->fix_correction = fix ? step : step * last->fix_correction;
      if (fix) last->fix = std::move(fix);
      return;
    }
  }
  tasks_.push_back({generation, Navigation{step, std::move(fix), step}});
  changed_.notify_one();
}

std::shared_ptr<const LocalMapView> MapWorker::View(uint64_t generation) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (generation != generation_ || !view_) return {};
  const auto correction = requested_navigation_ * view_->navigation.inverse();
  if ((correction.matrix() - Eigen::Matrix4d::Identity()).norm() < 1e-12)
    return view_;

  // 刚体修正可以立即供匹配使用；该视图复用已发布的几何索引。
  auto view = std::make_shared<LocalMapView>(*view_);
  for (auto& block : view->submaps)
    block.enu_from_submap = correction * block.enu_from_submap;
  view->last_keyframe_pose = correction * view->last_keyframe_pose;
  view->navigation = requested_navigation_;
  return view;
}

std::vector<SubmapUpdate> MapWorker::TakeChanges(uint64_t generation) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<SubmapUpdate> updates;
  if (generation != generation_) return updates;
  updates.reserve(changes_.size());
  for (auto& entry : changes_) updates.push_back(std::move(entry.second));
  changes_.clear();
  return updates;
}

void MapWorker::Flush() {
  std::unique_lock<std::mutex> lock(mutex_);
  idle_.wait(lock, [this] { return tasks_.empty() && !busy_; });
}

void MapWorker::Insert(const MapKeyframe& keyframe) {
  const auto& frame = *keyframe.frame;
  const auto time = frame.timestamp;
  if ((!keyframes_.empty() && time <= keyframes_.back().first) ||
      (!keyframe.force &&
       !submaps_.ShouldInsert(time, keyframe.pose, keyframe.stationary)))
    return;
  PointCloud::PclCloud cloud;
  if (!frame.full_reference) {
    cloud.reserve(frame.points.size());
    for (const auto& p : frame.points)
      cloud.emplace_back(p.position.x(), p.position.y(), p.position.z(),
                         p.intensity);
  }
  const auto& points = frame.full_reference ? *frame.full_reference : cloud;
  if (points.empty()) return;
  const auto id = submaps_.Insert(time, points, keyframe.pose);
  keyframes_.emplace_back(time, id);
  if (keyframes_.size() > config_.mapping.local_keyframes)
    keyframes_.pop_front();
  submaps_.SetLocalWindowStart(keyframes_.front().first);
  latest_position_ = keyframe.pose.translation();
  if (global_)
    submaps_.Optimize(time);
  else
    submaps_.DiscardInactiveGeometry();
}

void MapWorker::Publish(uint64_t generation) {
  auto updates = submaps_.TakeChanges();
  const auto first = keyframes_.empty() ? 0 : keyframes_.front().second;
  indices_.erase(indices_.begin(), indices_.lower_bound(first));
  const auto options = MapOptions(config_);
  for (const auto& update : updates) {
    if (update.id < first || update.points->empty()) continue;
    auto old = indices_.find(update.id);
    if (old != indices_.end() && old->second.points == update.points) {
      old->second.enu_from_submap = update.enu_from_submap;
      continue;
    }
    auto index = std::make_shared<VoxelMap>(options);
    index->Insert(*update.points);
    Eigen::Vector3d min =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d max = -min;
    for (const auto& p : *update.points) {
      const Eigen::Vector3d xyz(p.x, p.y, p.z);
      min = min.cwiseMin(xyz);
      max = max.cwiseMax(xyz);
    }
    indices_.insert_or_assign(
        update.id,
        LocalMapView::Submap{update.id, update.enu_from_submap, update.points,
                             std::move(index), min, max});
  }
  auto view = std::make_shared<LocalMapView>();
  view->generation = generation;
  view->revision = ++revision_;
  view->navigation = applied_navigation_;
  view->options = options;
  view->keyframe_count = submaps_.Keyframes();
  view->submap_count = submaps_.Size();
  if (!keyframes_.empty()) {
    view->last_keyframe = keyframes_.back().first;
    view->last_keyframe_pose = *submaps_.KeyframePose(view->last_keyframe);
  }
  const auto crop =
      Eigen::Vector3d(config_.lio.map_radius_m, config_.lio.map_radius_m,
                      config_.lio.map_height_m);
  const Eigen::Isometry3d map_from_enu = applied_navigation_.inverse();
  const Eigen::Vector3d map_position = map_from_enu * latest_position_;
  for (const auto& [id, block] : indices_) {
    const Eigen::Isometry3d pose = map_from_enu * block.enu_from_submap;
    const Eigen::Vector3d center = pose * ((block.min + block.max) * .5);
    const Eigen::Vector3d half_extent =
        pose.linear().cwiseAbs() * ((block.max - block.min) * .5);
    if (((center - map_position).cwiseAbs() - half_extent)
            .cwiseMax(0.)
            .cwiseQuotient(crop)
            .maxCoeff() <= 1.)
      view->submaps.push_back(block);
  }
  if (global_ && config_.visualization.enabled &&
      config_.visualization.map_hz > 0 &&
      (!geometry_ || geometry_keyframe_ != view->last_keyframe)) {
    auto cloud = std::make_shared<PointCloud::PclCloud>();
    for (const auto& block : view->submaps) {
      const auto pose = applied_navigation_.inverse() * block.enu_from_submap;
      for (const auto& p : *block.points) {
        const Eigen::Vector3d xyz = pose * Eigen::Vector3d(p.x, p.y, p.z);
        cloud->emplace_back(xyz.x(), xyz.y(), xyz.z(), p.intensity);
      }
    }
    geometry_ = std::move(cloud);
    geometry_keyframe_ = view->last_keyframe;
  }
  view->geometry = geometry_;
  std::lock_guard<std::mutex> lock(mutex_);
  if (generation != generation_) return;
  view_ = std::move(view);
  if (global_)
    for (auto& update : updates)
      changes_.insert_or_assign(update.id, std::move(update));
}

void MapWorker::Run() {
  for (;;) {
    std::deque<Task> batch;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      changed_.wait(lock, [this] { return stopping_ || !tasks_.empty(); });
      if (tasks_.empty()) return;
      busy_ = true;
      batch.swap(tasks_);
    }
    try {
      bool updated = false;
      std::optional<std::chrono::steady_clock::time_point> queued_keyframe;
      for (auto& task : batch) {
        if (auto* begin = std::get_if<BeginSession>(&task.payload)) {
          submaps_.Reset();
          keyframes_.clear();
          indices_.clear();
          applied_navigation_.setIdentity();
          geometry_.reset();
          latest_position_.setZero();
          global_ = begin->global;
          for (const auto& seed : begin->seeds) Insert(seed);
          updated = true;
        } else if (auto* keyframe = std::get_if<MapKeyframe>(&task.payload)) {
          const auto last = keyframes_.empty() ? 0 : keyframes_.back().first;
          Insert(*keyframe);
          if (!keyframes_.empty() && keyframes_.back().first != last) {
            updated = true;
            if (!queued_keyframe) queued_keyframe = task.queued_at;
          }
        } else {
          const auto& nav = std::get<Navigation>(task.payload);
          const bool shifted =
              (nav.correction.matrix() - Eigen::Matrix4d::Identity()).norm() >=
              1e-9;
          if (shifted) {
            submaps_.ApplyNavigationCorrection(nav.correction);
            applied_navigation_ = nav.correction * applied_navigation_;
            latest_position_ = nav.correction * latest_position_;
            updated = true;
          }
          if (nav.fix && global_) {
            const auto& fix = *nav.fix;
            submaps_.AddGnss(fix.time, fix.predicted, fix.measurement,
                             fix.sigma, nav.fix_correction);
            updated |= submaps_.Optimize(fix.time);
          }
        }
      }
      if (updated) Publish(batch.back().generation);
      if (queued_keyframe) {
        const double delay =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - *queued_keyframe)
                .count();
        LOG_EVERY_T(INFO, 5)
            << "关键帧地图更新: timestamp_ns=" << keyframes_.back().first
            << " publish_delay_ms=" << delay;
      }
    } catch (const std::exception& error) {
      LOG(ERROR) << "地图任务失败: " << error.what();
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      busy_ = false;
    }
    idle_.notify_all();
  }
}

}  // namespace SLAM::Localization
