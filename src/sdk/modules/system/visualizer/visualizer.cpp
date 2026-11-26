#include "modules/system/visualizer/visualizer.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <set>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "common/pose_sample.hpp"
#include "common/transform/coordinate.hpp"
#include "common/transform/reference_projector.hpp"

#if MSFSLAM_WITH_RERUN
#include <rerun.hpp>
#endif

namespace SLAM::Localization {
namespace {
using Clock = std::chrono::steady_clock;
constexpr uint64_t kPosePeriodNs = 50'000'000;    // 20 Hz, sensor time.
constexpr uint64_t kTrailPeriodNs = 200'000'000;  // 5 Hz, sensor time.
constexpr uint64_t kTrailChunkBuckets = 200;  // 每块约 10 秒，只重发变化块。
constexpr uint64_t kMaxTrailGapNs = 250'000'000;
constexpr auto kMaxQueueAge = std::chrono::milliseconds(250);

using Pose = DisplayPose;
struct EstimateTask {
  uint64_t begin;  // Original replay boundary, before downsampling.
  std::vector<Pose> poses;
};
struct GnssTask {
  uint64_t timestamp;
  Eigen::Vector3d position;
  std::optional<Eigen::Vector3d> predicted;
};
struct ReferenceTask {
  ReferenceState state;
};
struct ImageTask {
  std::shared_ptr<const Image> image;
};
struct PointCloudTask {
  std::shared_ptr<const PointCloud> point_cloud;
  Eigen::Isometry3d lidar_to_imu;
};
struct MapTask {
  std::shared_ptr<const PointCloud::PclCloud> points;
  Eigen::Isometry3d enu_from_map = Eigen::Isometry3d::Identity();
};
struct Task {
  std::variant<EstimateTask, ReferenceTask, GnssTask, ImageTask, PointCloudTask>
      payload;
  Clock::time_point queued_at = Clock::now();
  size_t bytes() const {
    if (const auto* image = std::get_if<ImageTask>(&payload))
      return sizeof(Task) +
             image->image->data.total() * image->image->data.elemSize();
    if (const auto* point_cloud = std::get_if<PointCloudTask>(&payload))
      return sizeof(Task) +
             point_cloud->point_cloud->cloud.points.capacity() *
                 sizeof(PointCloud::PointType) +
             point_cloud->point_cloud->point_time_offsets_s.capacity() *
                 sizeof(double);
    const auto* estimate = std::get_if<EstimateTask>(&payload);
    return sizeof(Task) +
           (estimate ? estimate->poses.capacity() * sizeof(Pose) : 0);
  }
};
bool ValidPose(const Pose& pose) {
  return pose.timestamp <= uint64_t(INT64_MAX) &&
         pose.position.cast<float>().allFinite() &&
         pose.orientation.coeffs().allFinite() &&
         std::abs(pose.orientation.norm() - 1.0) <= 1e-9;
}
}  // namespace

struct Visualizer::Impl {
  Impl(const VisualizerConfig& options,
       std::shared_ptr<ReferenceProjector> projection)
      : config(options), reference_projection(std::move(projection)) {
    if (!config.enabled) return;
    if (!config.IsValid()) {
      failed = true;
      LOG(ERROR) << "Invalid visualizer capacity; visualization disabled";
      return;
    }
#if MSFSLAM_WITH_RERUN
    try {
      accepting = true;
      worker = std::thread(&Impl::Run, this);
    } catch (const std::exception& error) {
      accepting = false;
      failed = true;
      LOG(ERROR) << "Visualizer startup failed: " << error.what();
    }
#else
    failed = true;
    LOG(WARNING) << "Visualization requested but MSFSLAM_WITH_RERUN=OFF";
#endif
  }
  ~Impl() { Stop(); }

  void DropFront() {  // Caller holds mutex.
    queued_bytes -= queue.front().bytes();
    queue.pop_front();
    ++dropped;
  }

  bool Push(Task task) {
    const auto bytes = task.bytes();
    if (bytes > config.queue_bytes) {
      ++dropped;
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!accepting) return false;
      while (!queue.empty() &&
             (queue.size() >= config.queue_capacity ||
              queued_bytes > config.queue_bytes - bytes ||
              Clock::now() - queue.front().queued_at > kMaxQueueAge))
        DropFront();
      queued_bytes += bytes;
      queue.push_back(std::move(task));
    }
    ready.notify_one();
    return true;
  }

  bool PushEstimate(EstimateTask task) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!accepting) return false;
      if (!estimate_begin || task.begin < *estimate_begin)
        estimate_begin = task.begin;
      estimate_slot.erase(estimate_slot.lower_bound(task.begin / kPosePeriodNs),
                          estimate_slot.end());
      for (auto& p : task.poses)
        estimate_slot.insert_or_assign(p.timestamp / kPosePeriodNs,
                                       std::move(p));
    }
    ready.notify_one();
    return true;
  }
  bool PushReference(ReferenceTask task) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!accepting) return false;
      const auto bucket = task.state.timestamp / kPosePeriodNs;
      auto it = reference_slot.find(bucket);
      if (it == reference_slot.end() ||
          task.state.timestamp <= it->second.state.timestamp)
        reference_slot.insert_or_assign(bucket, std::move(task));
    }
    ready.notify_one();
    return true;
  }

  bool Stop() {
    std::lock_guard<std::mutex> stop_lock(stop_mutex);
    {
      std::lock_guard<std::mutex> lock(mutex);
      accepting = false;
    }
    ready.notify_all();
    if (worker.joinable()) worker.join();
    return !failed;
  }

  bool PushMedia(Task task, bool is_image, uint64_t timestamp) {
    const double hz = is_image ? config.image_hz : config.lidar_hz;
    if (hz == 0) return true;
    if (task.bytes() > config.media_frame_bytes) {
      ++dropped;
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!accepting) return false;
      auto& previous = is_image ? image_time : point_cloud_time;
      const auto period = uint64_t(1e9 / hz);
      if (previous &&
          (timestamp <= *previous || timestamp - *previous < period))
        return true;
      previous = timestamp;
      auto& slot = is_image ? image_slot : point_cloud_slot;
      if (slot) ++dropped;
      slot = std::move(task);
    }
    ready.notify_one();
    return true;
  }

#if MSFSLAM_WITH_RERUN
  struct Trail {
    std::map<uint64_t, Pose>
        poses;  // One position per 50 ms sensor-time bucket.
    std::map<uint64_t, double> yaw_degrees;
    std::optional<uint64_t> drawn_at;
    bool dirty = false;
    std::set<uint64_t> dirty_chunks, drawn_chunks;
  };

  static rerun::Vec3D Vec(const Eigen::Vector3d& p) {
    return {float(p.x()), float(p.y()), float(p.z())};
  }
  static void At(const rerun::RecordingStream& rec, uint64_t timestamp) {
    rec.set_time_timestamp_nanos_since_epoch("sensor_time", int64_t(timestamp));
  }
  static void DrawPose(const rerun::RecordingStream& rec, const Pose& pose,
                       const Pose& values, const std::string& values_path,
                       const char* pose_path, double yaw_degrees) {
    At(rec, pose.timestamp);
    const auto r = values.orientation.toRotationMatrix();
    const double deg = 180.0 / std::acos(-1.0);
    const double angles[] = {deg * std::atan2(r(2, 1), r(2, 2)),
                             deg * std::asin(std::clamp(-r(2, 0), -1.0, 1.0)),
                             yaw_degrees};
    const char* names[] = {"roll", "pitch", "yaw"};
    for (int i = 0; i < 3; ++i) {
      rec.try_log(values_path + "/position/" + "xyz"[i],
                  rerun::Scalars(values.position[i]))
          .throw_on_failure();
      rec.try_log(values_path + "/attitude_deg/" + names[i],
                  rerun::Scalars(angles[i]))
          .throw_on_failure();
    }
    const auto& q = pose.orientation;
    rec.try_log(pose_path, rerun::Transform3D(Vec(pose.position),
                                              rerun::Quaternion::from_xyzw(
                                                  q.x(), q.y(), q.z(), q.w())))
        .throw_on_failure();
  }

  void Store(Trail& trail, const Pose& pose, const rerun::RecordingStream& rec,
             const char* values_path, const char* pose_path,
             bool force = false) {
    const auto bucket = pose.timestamp / kPosePeriodNs;
    const auto previous = trail.poses.find(bucket);
    // A forward sample in the same bucket only updates the stored trajectory.
    // Replayed samples at/before the stored time still correct historical
    // plots.
    const bool draw = previous == trail.poses.end() ||
                      pose.timestamp <= previous->second.timestamp;
    const bool changed =
        previous == trail.poses.end() ||
        previous->second.timestamp != pose.timestamp ||
        !previous->second.position.isApprox(pose.position, 1e-12) ||
        !previous->second.orientation.isApprox(pose.orientation, 1e-12);
    Pose values = pose;
    const auto rotation = values.orientation.toRotationMatrix();
    const double raw_yaw =
        std::atan2(rotation(1, 0), rotation(0, 0)) * 180 / std::acos(-1.0);
    double yaw_anchor = raw_yaw;
    auto previous_yaw = trail.yaw_degrees.lower_bound(bucket);
    if (previous_yaw != trail.yaw_degrees.begin())
      yaw_anchor = std::prev(previous_yaw)->second;
    else if (previous_yaw != trail.yaw_degrees.end())
      yaw_anchor = previous_yaw->second;
    else {
      // INS 可先于最终初始化开始记录，两条曲线的首个显示角选择同一 360° 分支。
      const auto& other = &trail == &reference_trail
                              ? estimate_trail.yaw_degrees
                              : reference_trail.yaw_degrees;
      if (!other.empty()) {
        auto yaw = other.lower_bound(bucket);
        if (yaw == other.end()) --yaw;
        yaw_anchor = yaw->second;
      }
    }
    const double unwrapped_yaw =
        raw_yaw + 360 * std::round((yaw_anchor - raw_yaw) / 360);
    trail.yaw_degrees.insert_or_assign(bucket, unwrapped_yaw);
    trail.poses.insert_or_assign(bucket, pose);

    if (changed || force) {
      trail.dirty = true;
      const auto chunk = bucket / kTrailChunkBuckets;
      trail.dirty_chunks.insert(chunk);
      // 下一块的共享端点也可能需要替换。
      if (trail.drawn_chunks.count(chunk + 1))
        trail.dirty_chunks.insert(chunk + 1);
      if (draw || force)
        DrawPose(rec, pose, values, values_path, pose_path, unwrapped_yaw);
    }
  }

  void DrawTrail(const rerun::RecordingStream& rec, Trail& trail,
                 const char* path, bool force = false) {
    if (!trail.dirty || trail.poses.empty()) return;
    const auto time = trail.poses.rbegin()->second.timestamp;
    if (!force && trail.drawn_at && time >= *trail.drawn_at &&
        time - *trail.drawn_at < kTrailPeriodNs)
      return;
    for (auto chunk : trail.dirty_chunks) {
      auto begin = trail.poses.lower_bound(chunk * kTrailChunkBuckets);
      auto end = trail.poses.lower_bound((chunk + 1) * kTrailChunkBuckets);
      const std::string entity =
          std::string(path) + "/chunk_" + std::to_string(chunk);
      if (begin == end) {
        if (trail.drawn_chunks.erase(chunk))
          rec.try_log_static(entity, rerun::LineStrips3D::clear_fields())
              .throw_on_failure();
        continue;
      }
      if (begin != trail.poses.begin()) --begin;  // 块间共享一个端点。
      std::vector<rerun::LineStrip3D> strips;
      std::vector<rerun::Vec3D> points;
      std::optional<uint64_t> previous;
      for (auto it = begin; it != end; ++it) {
        const auto& pose = it->second;
        if (previous && pose.timestamp - *previous > kMaxTrailGapNs) {
          if (points.size() >= 2) strips.emplace_back(std::move(points));
          points.clear();
        }
        points.push_back(Vec(pose.position));
        previous = pose.timestamp;
      }
      if (points.size() >= 2) strips.emplace_back(std::move(points));
      rec.try_log_static(entity,
                         rerun::LineStrips3D(std::move(strips))
                             .with_colors(&trail == &reference_trail
                                              ? rerun::Rgba32{40, 220, 240}
                                              : rerun::Rgba32{255, 165, 40}))
          .throw_on_failure();
      trail.drawn_chunks.insert(chunk);
    }
    trail.dirty_chunks.clear();
    trail.drawn_at = time;
    trail.dirty = false;
  }

  void Begin(const rerun::RecordingStream& rec, const Pose& pose) {
    session_start = pose;
    for (auto* trail : {&estimate_trail, &reference_trail}) {
      const std::string path = trail == &estimate_trail
                                   ? "world/estimate/trajectory"
                                   : "world/ins/trajectory";
      for (auto chunk : trail->drawn_chunks)
        rec.try_log_static(path + "/chunk_" + std::to_string(chunk),
                           rerun::LineStrips3D::clear_fields())
            .throw_on_failure();
      trail->drawn_chunks.clear();
      trail->drawn_at.reset();
    }
    estimate_trail = {};
    // INS 从接收起保留完整会话；同步插值缓存的裁剪不影响轨迹。
    reference_trail.yaw_degrees.clear();
    for (const auto& [bucket, sample] : reference_trail.poses)
      reference_trail.dirty_chunks.insert(bucket / kTrailChunkBuckets);
    reference_trail.dirty = true;
    gnss_points.clear();
    antenna_points.clear();
    gnss_drawn_at.reset();
    gnss_dirty = false;
    ClearMaps(rec);
    rec.try_log_static(
           "world/estimate",
           rerun::Transform3D(rerun::Vec3D{0, 0, 0},
                              rerun::Quaternion::from_xyzw(0, 0, 0, 1)))
        .throw_on_failure();
    At(rec, pose.timestamp);
    rec.try_log("world/estimate/trajectory",
                rerun::LineStrips3D::clear_fields())
        .throw_on_failure();
    rec.try_log("world/estimate/gnss", rerun::Points3D::clear_fields())
        .throw_on_failure();
    rec.try_log("world/estimate/predicted_antenna",
                rerun::Points3D::clear_fields())
        .throw_on_failure();
    rec.try_log_static(
           "world/ins",
           rerun::Transform3D(rerun::Vec3D{0, 0, 0},
                              rerun::Quaternion::from_xyzw(0, 0, 0, 1)))
        .throw_on_failure();
    rec.try_log_static(
           "world/ins/imu",
           rerun::Arrows3D::from_vectors(
               {{.5f, 0, 0}, {0, .5f, 0}, {0, 0, .5f}})
               .with_colors({{255, 0, 0}, {0, 255, 0}, {0, 0, 255}}))
        .throw_on_failure();
    rec.try_log("world/ins/trajectory", rerun::LineStrips3D::clear_fields())
        .throw_on_failure();
  }

  void Log(const rerun::RecordingStream& rec, const EstimateTask& task) {
    if (!session_start ||
        task.poses.back().timestamp < session_start->timestamp)
      return;
    // 替换完整回放后缀；保留相同采样桶以抑制 IMU 高频重复绘制。
    auto incoming = task.poses.begin();
    for (auto it = estimate_trail.poses.lower_bound(task.begin / kPosePeriodNs);
         it != estimate_trail.poses.end();) {
      while (incoming != task.poses.end() &&
             incoming->timestamp / kPosePeriodNs < it->first)
        ++incoming;
      if (incoming != task.poses.end() &&
          incoming->timestamp / kPosePeriodNs == it->first) {
        ++it;
        continue;
      }
      const auto chunk = it->first / kTrailChunkBuckets;
      estimate_trail.dirty_chunks.insert(chunk);
      if (estimate_trail.drawn_chunks.count(chunk + 1))
        estimate_trail.dirty_chunks.insert(chunk + 1);
      estimate_trail.dirty = true;
      estimate_trail.yaw_degrees.erase(it->first);
      it = estimate_trail.poses.erase(it);
    }
    for (const auto& pose : task.poses)
      if (pose.timestamp >= session_start->timestamp) {
        Store(estimate_trail, pose, rec, "filter/state", "world/estimate/imu");
      }
  }

  void Log(const rerun::RecordingStream& rec, const ReferenceTask& task) {
    const auto sample = reference_projection->Project(task.state);
    if (!sample) {
      deferred_references.insert_or_assign(task.state.timestamp / kPosePeriodNs,
                                           task);
      return;
    }
    Store(reference_trail, *sample, rec, "reference/aligned", "world/ins/imu");
  }

  void Log(const rerun::RecordingStream&, const GnssTask& task) {
    if (!session_start || task.timestamp < session_start->timestamp) return;
    gnss_points.insert_or_assign(task.timestamp, task.position);
    if (task.predicted)
      antenna_points.insert_or_assign(task.timestamp, *task.predicted);
    while (gnss_points.size() > config.trajectory_points)
      gnss_points.erase(gnss_points.begin());
    while (antenna_points.size() > config.trajectory_points)
      antenna_points.erase(antenna_points.begin());
    gnss_dirty = true;
  }
  void DrawGnss(const rerun::RecordingStream& rec, bool force = false) {
    if (!gnss_dirty || gnss_points.empty()) return;
    const auto time = gnss_points.rbegin()->first;
    if (!force && gnss_drawn_at && time >= *gnss_drawn_at &&
        time - *gnss_drawn_at < kTrailPeriodNs)
      return;
    std::vector<rerun::Vec3D> points;
    points.reserve(gnss_points.size());
    for (const auto& [timestamp, position] : gnss_points)
      points.push_back(Vec(position));
    At(rec, time);
    rec.try_log("world/estimate/gnss", rerun::Points3D(std::move(points))
                                           .with_radii(.12f)
                                           .with_colors({{70, 240, 80}}))
        .throw_on_failure();
    gnss_drawn_at = time;
    std::vector<rerun::Vec3D> antenna;
    antenna.reserve(antenna_points.size());
    for (const auto& [timestamp, position] : antenna_points)
      antenna.push_back(Vec(position));
    rec.try_log("world/estimate/predicted_antenna",
                rerun::Points3D(std::move(antenna))
                    .with_radii(.08f)
                    .with_colors({{255, 170, 40}}))
        .throw_on_failure();
    gnss_dirty = false;
  }

  void Log(const rerun::RecordingStream& rec, const ImageTask& task) {
    try {
      const auto& source = task.image->data;
      cv::Mat display = source;
      if (source.cols > config.image_max_width) {
        const double scale = double(config.image_max_width) / source.cols;
        cv::resize(source, display,
                   cv::Size(config.image_max_width,
                            std::max(1, int(std::lround(source.rows * scale)))),
                   0, 0, cv::INTER_AREA);
      }
      if (display.channels() == 4)
        cv::cvtColor(display, display, cv::COLOR_BGRA2BGR);
      std::vector<uint8_t> jpeg;
      if (!cv::imencode(".jpg", display, jpeg,
                        {cv::IMWRITE_JPEG_QUALITY, config.image_jpeg_quality}))
        return;
      At(rec, task.image->meas_ts_ns);
      rec.try_log(
             "camera/image",
             rerun::EncodedImage::from_bytes(
                 std::move(jpeg), rerun::components::MediaType("image/jpeg")))
          .throw_on_failure();
    } catch (const cv::Exception& error) {
      LOG_EVERY_T(WARNING, 5.0) << "Image display skipped: " << error.what();
    }
  }

  void Log(const rerun::RecordingStream& rec, const PointCloudTask& task) {
    const auto& point_cloud = *task.point_cloud;
    const auto& cloud = point_cloud.cloud;
    const size_t stride = 1 + (cloud.size() - 1) / config.lidar_max_points;
    std::vector<rerun::Vec3D> positions;
    std::vector<double> intensities;
    positions.reserve(std::min(cloud.size(), config.lidar_max_points));
    if (point_cloud.has_intensity) intensities.reserve(positions.capacity());
    for (size_t i = 0; i < cloud.size(); i += stride) {
      const auto& point = cloud[i];
      const Eigen::Vector3d position =
          task.lidar_to_imu * Eigen::Vector3d(point.x, point.y, point.z);
      if (!position.cast<float>().allFinite()) continue;
      positions.push_back(Vec(position));
      if (point_cloud.has_intensity) intensities.push_back(point.intensity);
    }
    if (positions.empty()) return;
    auto points = rerun::Points3D(std::move(positions)).with_radii(0.025f);
    if (!intensities.empty()) {
      const auto [low, high] =
          std::minmax_element(intensities.begin(), intensities.end());
      const double span = std::max(1e-12, *high - *low);
      std::vector<rerun::Rgba32> colors;
      colors.reserve(intensities.size());
      for (double intensity : intensities) {
        const auto gray =
            uint8_t(40 + 215 * std::clamp((intensity - *low) / span, 0.0, 1.0));
        colors.emplace_back(gray, gray, gray);
      }
      points = std::move(points).with_colors(std::move(colors));
    } else {
      points = std::move(points).with_colors({{160, 210, 255}});
    }
    At(rec, point_cloud.meas_ts_ns);
    rec.try_log("sensors/imu/points", points).throw_on_failure();
  }

  using MapPositions = std::vector<std::array<float, 3>>;
  using MapChunks = std::map<DisplayMapKey, MapPositions>;
  struct PendingStaticMapEntity {
    bool is_transform = false;
    bool clear_points = false;
    bool global = false;
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    DisplayMapKey key{};
    uint64_t submap = 0;
  };
  MapChunks drawn_global_map, drawn_local_map;
  struct DrawnSubmap {
    std::shared_ptr<const PointCloud::PclCloud> geometry;
    std::shared_ptr<const std::vector<DisplayPose>> keyframes;
    Eigen::Isometry3d anchor = Eigen::Isometry3d::Identity();
    MapChunks chunks;
  };
  std::map<uint64_t, DrawnSubmap> drawn_submaps;
  std::optional<MapTask> drawn_local;
  std::map<std::string, PendingStaticMapEntity> pending_static_map;
  std::set<uint64_t> pending_submap_trajectories;
  bool pending_static_map_clear = false;

  static std::string MapPath(const DisplayMapKey& key, bool global,
                             uint64_t submap = 0) {
    return std::string("world/estimate/map/") +
           (global ? "global/" : "local/") +
           (submap ? "submap_" + std::to_string(submap) + "/" : "") +
           std::to_string(key[0]) + "_" + std::to_string(key[1]) + "_" +
           std::to_string(key[2]);
  }
  static void DrawTransform(const rerun::RecordingStream& rec,
                            const std::string& path,
                            const Eigen::Isometry3d& transform) {
    const Eigen::Quaterniond q(transform.linear());
    rec.try_log_static(
           path, rerun::Transform3D(
                     Vec(transform.translation()),
                     rerun::Quaternion::from_xyzw(float(q.x()), float(q.y()),
                                                  float(q.z()), float(q.w()))))
        .throw_on_failure();
  }
  void RememberTransform(const std::string& path,
                         const Eigen::Isometry3d& transform) {
    PendingStaticMapEntity pending;
    pending.is_transform = true;
    pending.transform = transform;
    pending_static_map.insert_or_assign(path, std::move(pending));
  }
  void DrawPositions(const rerun::RecordingStream& rec,
                     const DisplayMapKey& key, const MapPositions& positions,
                     bool global, uint64_t submap = 0) {
    const auto path = MapPath(key, global, submap);
    if (positions.empty()) {
      rec.try_log_static(path, rerun::Points3D::clear_fields())
          .throw_on_failure();
      PendingStaticMapEntity pending;
      pending.clear_points = true;
      pending.global = global;
      pending.key = key;
      pending.submap = submap;
      pending_static_map.insert_or_assign(path, std::move(pending));
      return;
    }
    std::vector<rerun::Vec3D> points;
    points.reserve(positions.size());
    for (const auto& p : positions) points.emplace_back(p[0], p[1], p[2]);
    rec.try_log_static(path,
                       rerun::Points3D(std::move(points))
                           .with_radii(global ? .025f : .04f)
                           .with_colors(global ? rerun::Rgba32{125, 155, 190}
                                               : rerun::Rgba32{255, 210, 60}))
        .throw_on_failure();
    PendingStaticMapEntity pending;
    pending.global = global;
    pending.key = key;
    pending.submap = submap;
    pending_static_map.insert_or_assign(path, std::move(pending));
    ++map_geometry_writes;
  }
  void DrawMapChunk(const rerun::RecordingStream& rec, const DisplayMapKey& key,
                    const PointCloud::PclCloud& cloud, bool global,
                    uint64_t submap = 0) {
    auto& drawn = submap ? drawn_submaps.at(submap).chunks
                         : (global ? drawn_global_map : drawn_local_map);
    MapPositions positions;
    positions.reserve(cloud.size());
    for (const auto& p : cloud)
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
        positions.push_back({p.x, p.y, p.z});
    std::sort(positions.begin(), positions.end());
    auto previous = drawn.find(key);
    if (previous != drawn.end() && previous->second == positions) return;
    if (positions.empty()) {
      if (previous != drawn.end()) {
        DrawPositions(rec, key, {}, global, submap);
        drawn.erase(previous);
      }
      return;
    }
    DrawPositions(rec, key, positions, global, submap);
    drawn.insert_or_assign(key, std::move(positions));
  }
  void DrawGeometry(const rerun::RecordingStream& rec,
                    const PointCloud::PclCloud& cloud, bool global = false,
                    uint64_t submap = 0) {
    const auto chunks = DisplayMap::Split(cloud, config.map_voxel_size_m);
    auto& drawn = submap ? drawn_submaps.at(submap).chunks : drawn_local_map;
    std::vector<DisplayMapKey> removed;
    for (const auto& [key, positions] : drawn)
      if (chunks.find(key) == chunks.end()) removed.push_back(key);
    for (const auto& key : removed) DrawMapChunk(rec, key, {}, global, submap);
    for (const auto& [key, points] : chunks)
      DrawMapChunk(rec, key, *points, global, submap);
  }
  void DrawMap(const rerun::RecordingStream& rec, const MapTask& map) {
    if (!drawn_local || !drawn_local->enu_from_map.matrix().isApprox(
                            map.enu_from_map.matrix(), 1e-12)) {
      DrawTransform(rec, "world/estimate/map/local", map.enu_from_map);
      RememberTransform("world/estimate/map/local", map.enu_from_map);
    }
    if (!drawn_local || drawn_local->points != map.points)
      DrawGeometry(rec, *map.points);
    drawn_local = map;
  }
  void DrawSubmapTrajectory(const rerun::RecordingStream& rec, uint64_t id,
                            const std::vector<DisplayPose>* keyframes) {
    std::vector<rerun::LineStrip3D> strips;
    if (keyframes && keyframes->size() > 1) {
      std::vector<rerun::Vec3D> points;
      points.reserve(keyframes->size());
      for (const auto& pose : *keyframes) points.push_back(Vec(pose.position));
      strips.emplace_back(std::move(points));
    }
    rec.try_log_static("world/estimate/map/global/submap_" + std::to_string(id) +
                           "/trajectory",
                       rerun::LineStrips3D(std::move(strips))
                           .with_colors(rerun::Rgba32{110, 220, 115}))
        .throw_on_failure();
  }
  void DrawSubmap(const rerun::RecordingStream& rec,
                  const SubmapUpdate& update) {
    auto& old = drawn_submaps[update.id];
    if (!old.geometry ||
        !old.anchor.matrix().isApprox(update.enu_from_submap.matrix(), 1e-12)) {
      const auto path =
          "world/estimate/map/global/submap_" + std::to_string(update.id);
      DrawTransform(rec, path, update.enu_from_submap);
      RememberTransform(path, update.enu_from_submap);
    }
    if (old.geometry != update.points)
      DrawGeometry(rec, *update.points, true, update.id);
    if (old.keyframes != update.keyframes) {
      DrawSubmapTrajectory(rec, update.id, update.keyframes.get());
      pending_submap_trajectories.insert(update.id);
    }
    old.geometry = update.points;
    old.keyframes = update.keyframes;
    old.anchor = update.enu_from_submap;
  }
  void ClearMaps(const rerun::RecordingStream& rec) {
    for (const auto& [key, points] : drawn_global_map)
      DrawPositions(rec, key, {}, true);
    for (const auto& [key, points] : drawn_local_map)
      DrawPositions(rec, key, {}, false);
    for (const auto& [id, submap] : drawn_submaps) {
      for (const auto& [key, points] : submap.chunks)
        DrawPositions(rec, key, {}, true, id);
      if (submap.keyframes) DrawSubmapTrajectory(rec, id, nullptr);
    }
    drawn_global_map.clear();
    drawn_local_map.clear();
    drawn_submaps.clear();
    drawn_local.reset();
    pending_static_map.clear();
    pending_submap_trajectories.clear();
    pending_static_map_clear = true;
  }
  // 连接恢复时只刷新动态轨迹；地图的未确认变更由 Flush 按实体增量补发。
  void RefreshDynamic() {
    for (auto* trail : {&estimate_trail, &reference_trail}) {
      trail->dirty_chunks = trail->drawn_chunks;
      trail->dirty = true;
      trail->drawn_at.reset();
    }
    gnss_dirty = true;
    gnss_drawn_at.reset();
  }
  bool Flush(const rerun::RecordingStream& rec) {
    auto error = rec.flush_blocking(.25f);
    const auto handle_transport_error = [&](const auto& flush_error) {
      ++flush_timeouts;
      transport_degraded = true;
      LOG_EVERY_T(WARNING, 5) << "Rerun 发送超时，继续处理最新数据并等待恢复: "
                              << flush_error.description;
      // 长时间断开时定期替换 sink，释放 SDK 内部尚未送达的积压。
      // 地图只缓存并补发断流期间发生变化的实体，不重传整张地图。
      if (flush_error.code == rerun::ErrorCode::RecordingStreamFlushFailure ||
          Clock::now() - reconnected_at >= std::chrono::seconds(5)) {
        rec.connect_grpc(config.url, std::chrono::duration<float>(.25f))
            .throw_on_failure();
        reconnected_at = Clock::now();
      }
    };
    if (error.is_err() && config.recording_path.empty() &&
        (error.code == rerun::ErrorCode::RecordingStreamFlushTimeout ||
         error.code == rerun::ErrorCode::RecordingStreamFlushFailure)) {
      handle_transport_error(error);
      return false;
    }
    error.throw_on_failure();
    if (transport_degraded) {
      LOG(INFO) << "Rerun 发送恢复，补发断流期间变化的地图实体";
      if (pending_static_map_clear)
        rec.try_log_static("world/estimate/map", rerun::Clear::RECURSIVE)
            .throw_on_failure();
      for (const auto& [path, pending] : pending_static_map) {
        if (pending.is_transform) {
          DrawTransform(rec, path, pending.transform);
        } else {
          const MapChunks* chunks = nullptr;
          if (pending.submap) {
            const auto submap = drawn_submaps.find(pending.submap);
            if (submap != drawn_submaps.end()) chunks = &submap->second.chunks;
          } else {
            chunks = pending.global ? &drawn_global_map : &drawn_local_map;
          }
          const auto found =
              chunks ? chunks->find(pending.key) : MapChunks::const_iterator{};
          if (pending.clear_points || !chunks || found == chunks->end()) {
            rec.try_log_static(path, rerun::Points3D::clear_fields())
                .throw_on_failure();
            continue;
          }
          std::vector<rerun::Vec3D> points;
          points.reserve(found->second.size());
          for (const auto& p : found->second)
            points.emplace_back(p[0], p[1], p[2]);
          rec.try_log_static(
                 path,
                 rerun::Points3D(std::move(points))
                     .with_radii(path.find("/local/") != std::string::npos
                                     ? .04f
                                     : .025f)
                     .with_colors(path.find("/local/") != std::string::npos
                                      ? rerun::Rgba32{255, 210, 60}
                                      : rerun::Rgba32{125, 155, 190}))
              .throw_on_failure();
        }
      }
      for (auto id : pending_submap_trajectories)
        DrawSubmapTrajectory(rec, id, drawn_submaps.at(id).keyframes.get());
      error = rec.flush_blocking(.25f);
      if (error.is_err() && config.recording_path.empty() &&
          (error.code == rerun::ErrorCode::RecordingStreamFlushTimeout ||
           error.code == rerun::ErrorCode::RecordingStreamFlushFailure)) {
        handle_transport_error(error);
        return false;
      }
      error.throw_on_failure();
      transport_degraded = false;
      refresh_pending = true;
    }
    pending_static_map.clear();
    pending_submap_trajectories.clear();
    pending_static_map_clear = false;
    return true;
  }
  bool transport_degraded = false, refresh_pending = false;
  Clock::time_point reconnected_at = Clock::now();
  uint64_t map_geometry_writes = 0;

  void Run() {
    try {
      rerun::RecordingStream rec("msfslam");
      if (config.recording_path.empty())
        rec.connect_grpc(config.url, std::chrono::duration<float>(0.25f))
            .throw_on_failure();
      else
        rec.save(config.recording_path).throw_on_failure();
      if (!config.blueprint_path.empty())
        rec.try_log_file_from_path(config.blueprint_path).throw_on_failure();
      rec.log_static("world", rerun::ViewCoordinates::RIGHT_HAND_Z_UP);
      rec.log_static("sensors", rerun::ViewCoordinates::FLU);
      const auto axes =
          rerun::Arrows3D::from_vectors(
              {{0.5f, 0, 0}, {0, 0.5f, 0}, {0, 0, 0.5f}})
              .with_colors({{255, 0, 0}, {0, 255, 0}, {0, 0, 255}});
      rec.log_static("world/estimate/imu", axes);
      rec.log_static("world/ins/imu", axes);
      rec.log_static("sensors/imu", axes);
      rec.log_static("world/estimate/trajectory",
                     rerun::LineStrips3D().with_colors({{255, 165, 40}}));
      rec.log_static("world/ins/trajectory",
                     rerun::LineStrips3D().with_colors({{40, 220, 240}}));
      const char* angles[] = {"roll", "pitch", "yaw"};
      for (bool reference : {false, true}) {
        const std::string prefix =
            reference ? "reference/aligned" : "filter/state";
        const std::string name = reference ? "INS" : "estimate";
        const rerun::Rgba32 color = reference ? rerun::Rgba32{40, 220, 240}
                                              : rerun::Rgba32{255, 165, 40};
        for (int i = 0; i < 3; ++i) {
          rec.log_static(
              prefix + "/position/" + "xyz"[i],
              rerun::SeriesLines().with_names(name.c_str()).with_colors(color));
          rec.log_static(
              prefix + "/attitude_deg/" + angles[i],
              rerun::SeriesLines().with_names(name.c_str()).with_colors(color));
        }
      }
      LOG(INFO) << "Visualizer: pose/RPY 20 Hz, trajectories 5 Hz, image "
                << config.image_hz << " Hz, point_cloud " << config.lidar_hz
                << " Hz; output: "
                << (config.recording_path.empty() ? config.url
                                                  : config.recording_path);
      auto flushed_at = Clock::now();
      for (;;) {
        std::deque<Task> batch;
        std::optional<Task> image;
        std::optional<Task> point_cloud;
        std::optional<MapTask> map;
        DisplayMapChunks global_maps;
        std::map<uint64_t, SubmapUpdate> submaps;
        bool clear_maps = false;
        std::optional<Pose> session;
        std::map<uint64_t, Pose> estimates;
        std::map<uint64_t, ReferenceTask> reference_batch;
        std::optional<uint64_t> changed;
        {
          std::unique_lock<std::mutex> lock(mutex);
          ready.wait_for(lock, std::chrono::milliseconds(500), [&] {
            return !queue.empty() || image_slot || point_cloud_slot ||
                   map_slot || !global_map_slots.empty() ||
                   !submap_slots.empty() || clear_maps_slot ||
                   refresh_pending || session_slot || !estimate_slot.empty() ||
                   !reference_slot.empty() || !accepting;
          });
          if (queue.empty() && !image_slot && !point_cloud_slot && !map_slot &&
              global_map_slots.empty() && !session_slot &&
              estimate_slot.empty() && reference_slot.empty() &&
              submap_slots.empty() && !clear_maps_slot && !refresh_pending) {
            if (!accepting) break;
          }
          while (queue.size() > 1 &&
                 Clock::now() - queue.front().queued_at > kMaxQueueAge)
            DropFront();
          batch.swap(queue);
          image.swap(image_slot);
          point_cloud.swap(point_cloud_slot);
          map.swap(map_slot);
          global_maps.swap(global_map_slots);
          submaps.swap(submap_slots);
          clear_maps = std::exchange(clear_maps_slot, false);
          session.swap(session_slot);
          estimates.swap(estimate_slot);
          reference_batch.swap(reference_slot);
          changed.swap(estimate_begin);
          queued_bytes = 0;
        }
        if (refresh_pending) {
          refresh_pending = false;
          RefreshDynamic();
        }
        if (clear_maps) ClearMaps(rec);
        if (session) Begin(rec, *session);
        for (const auto& [bucket, task] : reference_batch) Log(rec, task);
        Eigen::Vector3d origin;
        bool ellipsoid;
        if (!deferred_references.empty() &&
            CoordinateTrans::GetInstance()->GetOrigin(&origin, &ellipsoid)) {
          auto deferred = std::move(deferred_references);
          deferred_references.clear();
          for (const auto& [bucket, task] : deferred) Log(rec, task);
        }
        if (!estimates.empty()) {
          EstimateTask task{*changed, {}};
          task.poses.reserve(estimates.size());
          for (auto& [bucket, pose] : estimates)
            task.poses.push_back(std::move(pose));
          Log(rec, task);
        }
        for (const auto& task : batch)
          std::visit([&](const auto& payload) { Log(rec, payload); },
                     task.payload);
        for (const auto* media : {&image, &point_cloud}) {
          if (!*media) continue;
          if (Clock::now() - (*media)->queued_at > kMaxQueueAge) {
            ++dropped;
            continue;
          }
          std::visit([&](const auto& payload) { Log(rec, payload); },
                     (*media)->payload);
        }
        if (map) DrawMap(rec, *map);
        for (const auto& [id, update] : submaps) DrawSubmap(rec, update);
        for (const auto& [key, points] : global_maps)
          DrawMapChunk(rec, key, *points, true);
        DrawGnss(rec);
        DrawTrail(rec, estimate_trail, "world/estimate/trajectory");
        DrawTrail(rec, reference_trail, "world/ins/trajectory");
        // The SDK micro-batches asynchronously. Bound network waits to at most
        // one flush per 50 ms, rather than forcing a round-trip per sensor
        // task.
        if (Clock::now() - flushed_at >= std::chrono::milliseconds(50)) {
          Flush(rec);
          flushed_at = Clock::now();
        }
        ++output_batches;
        LOG_EVERY_T(INFO, 5) << "Rerun 输出状态: batches=" << output_batches
                             << " map_geometry_writes=" << map_geometry_writes
                             << " flush_timeouts=" << flush_timeouts
                             << " retrying=" << transport_degraded
                             << " dropped=" << dropped.load();
      }
      DrawGnss(rec, true);
      DrawTrail(rec, estimate_trail, "world/estimate/trajectory", true);
      DrawTrail(rec, reference_trail, "world/ins/trajectory", true);
      LOG(INFO) << "完整轨迹保存: estimate_points="
                << estimate_trail.poses.size()
                << " ins_points=" << reference_trail.poses.size()
                << " estimate_chunks=" << estimate_trail.drawn_chunks.size()
                << " ins_chunks=" << reference_trail.drawn_chunks.size();
      if (!Flush(rec)) {
        failed = true;
        LOG(ERROR) << "Rerun 停止时仍未发送完成；定位和离线保存不受影响";
      }
    } catch (const std::exception& error) {
      failed = true;
      LOG(ERROR) << "Visualizer disabled: " << error.what();
    }
    std::lock_guard<std::mutex> lock(mutex);
    accepting = false;
    dropped += queue.size() + size_t(bool(image_slot)) +
               size_t(bool(point_cloud_slot));
    queue.clear();
    image_slot.reset();
    point_cloud_slot.reset();
    map_slot.reset();
    global_map_slots.clear();
    submap_slots.clear();
    session_slot.reset();
    estimate_slot.clear();
    reference_slot.clear();
    estimate_begin.reset();
    queued_bytes = 0;
  }

  std::map<uint64_t, ReferenceTask> deferred_references;
  std::optional<Pose> session_start;
  std::map<uint64_t, Eigen::Vector3d> gnss_points;
  std::map<uint64_t, Eigen::Vector3d> antenna_points;
  std::optional<uint64_t> gnss_drawn_at;
  bool gnss_dirty = false;
  Trail estimate_trail;
  Trail reference_trail;
#endif
  const VisualizerConfig config;
  const std::shared_ptr<ReferenceProjector> reference_projection;
  std::atomic<bool> accepting{false};
  std::atomic<bool> failed{false};
  std::atomic<uint64_t> dropped{0};
  std::atomic<uint64_t> flush_timeouts{0}, output_batches{0};
  std::mutex mutex;
  std::mutex stop_mutex;
  std::condition_variable ready;
  std::deque<Task> queue;
  // 位姿按时间桶合并修正，参考按时间桶累积，不随媒体过载丢失历史。
  std::map<uint64_t, Pose> estimate_slot;
  std::map<uint64_t, ReferenceTask> reference_slot;
  std::optional<uint64_t> estimate_begin;
  size_t queued_bytes = 0;
  std::optional<Task> image_slot;
  std::optional<Task> point_cloud_slot;
  std::optional<MapTask> map_slot;
  DisplayMapChunks global_map_slots;
  std::map<uint64_t, SubmapUpdate> submap_slots;
  bool clear_maps_slot = false;
  std::optional<Pose> session_slot;
  std::optional<uint64_t> gnss_time;
  std::optional<uint64_t> image_time;
  std::optional<uint64_t> point_cloud_time;
  std::thread worker;
};

Visualizer::Visualizer(const VisualizerConfig& config,
                       std::shared_ptr<ReferenceProjector> projection)
    : impl_(std::make_unique<Impl>(
          config, projection ? std::move(projection)
                             : std::make_shared<ReferenceProjector>())) {}
Visualizer::~Visualizer() = default;
bool Visualizer::enabled() const { return impl_->accepting; }
VisualizationStatus Visualizer::status() const {
  return {impl_->config.enabled,        impl_->accepting.load(),
          impl_->failed.load(),         impl_->output_batches.load(),
          impl_->flush_timeouts.load(), impl_->dropped.load()};
}
uint64_t Visualizer::dropped() const { return impl_->dropped; }
bool Visualizer::Stop() { return impl_->Stop(); }

bool Visualizer::BeginSession(const SensorState& state) {
  Pose pose{state.timestamp_, state.nominal_state_.p(),
            state.nominal_state_.q()};
  if (!enabled() || !ValidPose(pose)) return false;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->accepting) return false;
    impl_->session_slot = pose;
    impl_->estimate_slot.clear();
    impl_->estimate_begin.reset();
    impl_->map_slot.reset();
    impl_->global_map_slots.clear();
    impl_->submap_slots.clear();
    impl_->clear_maps_slot = false;
    impl_->gnss_time.reset();
  }
  impl_->ready.notify_one();
  return true;
}
bool Visualizer::LogGnss(uint64_t timestamp, const Eigen::Vector3d& position,
                         std::optional<Eigen::Vector3d> prediction) {
  if (!enabled() || timestamp > uint64_t(INT64_MAX) ||
      !position.cast<float>().allFinite() ||
      (prediction && !prediction->cast<float>().allFinite()) ||
      impl_->config.gnss_hz == 0)
    return false;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->accepting) return false;
    if (impl_->gnss_time &&
        (timestamp <= *impl_->gnss_time ||
         timestamp - *impl_->gnss_time < uint64_t(1e9 / impl_->config.gnss_hz)))
      return true;
    impl_->gnss_time = timestamp;
  }
  return impl_->Push({GnssTask{timestamp, position, prediction}});
}
bool Visualizer::LogSubmaps(std::vector<SubmapUpdate> submaps) {
  if (!enabled() || impl_->config.map_hz == 0) return false;
  for (const auto& update : submaps)
    if (!update.id || !update.points ||
        !update.enu_from_submap.matrix().allFinite())
      return false;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->accepting) return false;
    for (auto& update : submaps)
      impl_->submap_slots.insert_or_assign(update.id, std::move(update));
  }
  impl_->ready.notify_one();
  return true;
}
bool Visualizer::ClearMaps() {
  if (!enabled()) return false;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->accepting) return false;
    impl_->map_slot.reset();
    impl_->global_map_slots.clear();
    impl_->submap_slots.clear();
    impl_->clear_maps_slot = true;
  }
  impl_->ready.notify_one();
  return true;
}

bool Visualizer::LogGlobalMap(DisplayMapChunks chunks) {
  if (!enabled() || impl_->config.map_hz == 0) return false;
  for (const auto& [key, cloud] : chunks)
    if (!cloud || cloud->size() > impl_->config.media_frame_bytes /
                                      sizeof(PointCloud::PointType))
      return false;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->accepting) return false;
    for (auto& [key, cloud] : chunks)
      impl_->global_map_slots.insert_or_assign(key, std::move(cloud));
  }
  impl_->ready.notify_one();
  return true;
}

bool Visualizer::LogStates(const std::map<uint64_t, SensorState>& states,
                           uint64_t from_time) {
  if (!enabled() || states.empty()) return false;
  const auto begin =
      states.lower_bound(from_time / kPosePeriodNs * kPosePeriodNs);
  if (begin == states.end()) return false;
  EstimateTask task{begin->first, {}};
  task.poses.reserve(std::min(
      states.size(),
      size_t(1 + (states.rbegin()->first - begin->first) / kPosePeriodNs)));
  for (auto it = begin; it != states.end(); ++it) {
    const auto& [timestamp, state] = *it;
    Pose pose{timestamp, state.nominal_state_.p(), state.nominal_state_.q()};
    if (timestamp != state.timestamp_ || !ValidPose(pose)) return false;
    if (task.poses.empty() || task.poses.back().timestamp / kPosePeriodNs !=
                                  timestamp / kPosePeriodNs)
      task.poses.push_back(std::move(pose));
  }
  return impl_->PushEstimate(std::move(task));
}

bool Visualizer::LogReference(const ReferenceState& reference) {
  if (!enabled() ||
      !ValidPose(
          {reference.timestamp, reference.position, reference.orientation}) ||
      (reference.geodetic && (std::abs(reference.position.x()) > 180 ||
                              std::abs(reference.position.y()) > 90)))
    return false;
  impl_->reference_projection->Observe(reference);
  return impl_->PushReference(ReferenceTask{reference});
}
bool Visualizer::LogImage(std::shared_ptr<const Image> image) {
  if (!enabled() || !image || !image->IsValid()) return false;
  const uint64_t time = image->meas_ts_ns;
  return impl_->PushMedia({ImageTask{std::move(image)}}, true, time);
}

bool Visualizer::LogPointCloud(std::shared_ptr<const PointCloud> point_cloud,
                               const Eigen::Isometry3d& lidar_to_imu) {
  if (!enabled() || !point_cloud || !point_cloud->IsValid() ||
      !lidar_to_imu.matrix().allFinite())
    return false;
  const auto rotation = lidar_to_imu.rotation();
  if (!(rotation.transpose() * rotation)
           .isApprox(Eigen::Matrix3d::Identity(), 1e-9) ||
      std::abs(rotation.determinant() - 1.0) > 1e-9 ||
      !lidar_to_imu.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1)))
    return false;
  const uint64_t time = point_cloud->meas_ts_ns;
  return impl_->PushMedia(
      {PointCloudTask{std::move(point_cloud), lidar_to_imu}}, false, time);
}
bool Visualizer::LogMap(std::shared_ptr<const PointCloud::PclCloud> world_map,
                        const Eigen::Isometry3d& enu_from_map) {
  if (!enu_from_map.matrix().allFinite()) return false;
  if (!enabled() || !world_map || impl_->config.map_hz == 0) return false;
  if (world_map->size() >
      impl_->config.media_frame_bytes / sizeof(PointCloud::PointType)) {
    ++impl_->dropped;
    LOG_EVERY_T(WARNING, 5.0) << "地图显示快照超过 media_frame_bytes，跳过显示";
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->accepting) return false;
    impl_->map_slot = MapTask{std::move(world_map), enu_from_map};
  }
  impl_->ready.notify_one();
  return true;
}

}  // namespace SLAM::Localization
