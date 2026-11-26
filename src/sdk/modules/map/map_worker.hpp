#pragma once

#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <thread>
#include <variant>

#include "common/config/config.hpp"
#include "modules/map/local_map_view.hpp"
#include "modules/map/submap_manager.hpp"

namespace SLAM::Localization {

struct LidarFrame;

struct MapKeyframe {
  std::shared_ptr<const LidarFrame> frame;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  bool stationary = false;
  bool force = false;
  bool turning = false;
};

struct MapGnssFix {
  uint64_t time = 0;
  Eigen::Vector3d predicted, measurement, sigma;
};

// 唯一的地图写线程。读取方可以持有已发布的地图版本继续匹配。
class MapWorker {
 public:
  explicit MapWorker(const LocalizationConfig& config);
  ~MapWorker();

  uint64_t Begin(bool global, std::vector<MapKeyframe> seeds = {});
  bool Submit(uint64_t generation, MapKeyframe frame);
  void Correct(uint64_t generation, const Eigen::Isometry3d& correction,
               std::optional<MapGnssFix> fix = {});
  void ObserveGnss(uint64_t generation, LoopGnssFix fix);
  std::shared_ptr<const LocalMapView> View(uint64_t generation) const;
  std::vector<SubmapUpdate> TakeChanges(uint64_t generation);
  void Flush();
  // 调用方先停止前端输入并排空地图任务。
  std::optional<SubmapGraph> FinalGraph(uint64_t generation);

 private:
  struct BeginSession {
    bool global;
    std::vector<MapKeyframe> seeds;
  };
  struct Navigation {
    Eigen::Isometry3d correction;
    std::optional<MapGnssFix> fix;
    Eigen::Isometry3d fix_correction;
  };
  using Payload =
      std::variant<BeginSession, MapKeyframe, Navigation, LoopGnssFix, SubmapGraphResult>;
  struct Task {
    uint64_t generation;
    Payload payload;
    std::chrono::steady_clock::time_point queued_at =
        std::chrono::steady_clock::now();
  };

  void Run();
  void Insert(const MapKeyframe& keyframe);
  void Publish(uint64_t generation);
  void SubmitGraphResult(SubmapGraphResult result);

  const LocalizationConfig config_;
  mutable std::mutex mutex_;
  std::condition_variable changed_, idle_;
  std::deque<Task> tasks_;
  uint64_t generation_ = 0;
  uint64_t last_loop_fix_ = 0;
  bool stopping_ = false, busy_ = false;
  std::shared_ptr<const LocalMapView> view_;
  std::map<uint64_t, SubmapUpdate> changes_;
  Eigen::Isometry3d requested_navigation_ = Eigen::Isometry3d::Identity();

  SubmapManager submaps_;
  std::deque<LoopGnssFix> pending_loop_fixes_;
  uint64_t graph_requested_at_ = 0;
  std::size_t graph_submaps_ = 0;
  std::deque<std::pair<uint64_t, uint64_t>> keyframes_;
  SubmapGraph::KeyframeClouds refinement_clouds_;
  std::size_t refinement_cloud_bytes_ = 0;
  bool refinement_archive_full_ = false;
  std::map<uint64_t, LocalMapView::Submap> indices_;
  Eigen::Isometry3d applied_navigation_ = Eigen::Isometry3d::Identity();
  Eigen::Vector3d latest_position_ = Eigen::Vector3d::Zero();
  bool global_ = false;
  uint64_t revision_ = 0;
  uint64_t geometry_keyframe_ = 0;
  std::shared_ptr<const PointCloud::PclCloud> geometry_;
  LoopClosure loop_closure_;
  std::thread thread_;
};

}  // namespace SLAM::Localization
