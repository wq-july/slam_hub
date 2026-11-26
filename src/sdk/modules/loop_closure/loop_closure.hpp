#pragma once

#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

#include "common/config/mapping_config.hpp"
#include "common/pose_sample.hpp"
#include "common/sensor/point_cloud.hpp"

namespace SLAM::Localization {

struct LoopGnssFix {
  uint64_t time = 0;
  Eigen::Vector3d measurement = Eigen::Vector3d::Zero();
  Eigen::Vector3d sigma = Eigen::Vector3d::Ones();
};

struct SubmapGraph {
  using KeyframeClouds = std::map<uint64_t, std::shared_ptr<const PointCloud::PclCloud>>;
  struct Edge {
    std::size_t history, current;
    Eigen::Isometry3d relative;
    Eigen::Matrix4d sqrt_information;
  };
  struct Fix {
    Eigen::Vector3d local, measurement, sigma;
  };
  struct Node {
    Eigen::Isometry3d anchor, from_previous;
    std::vector<Fix> fixes;
    std::vector<LoopGnssFix> loop_fixes;
    std::shared_ptr<const PointCloud::PclCloud> points;
    uint64_t timestamp = 0;
    std::shared_ptr<const std::vector<DisplayPose>> keyframes;
  };
  uint64_t generation = 0;
  std::size_t first_active = 0;
  std::vector<Node> nodes;
  std::vector<Edge> edges;
  KeyframeClouds keyframe_clouds;
};

struct SubmapGraphResult {
  struct Anchor {
    std::size_t index;
    Eigen::Isometry3d before, after;
  };
  uint64_t generation = 0;
  std::size_t first_active = 0;
  Eigen::Isometry3d boundary = Eigen::Isometry3d::Identity();
  std::vector<Anchor> anchors;
  std::vector<std::pair<std::size_t, Eigen::Isometry3d>> fixed_loop_nodes;
  std::size_t loop_edges = 0;
};

// 后台读取只读子图快照，地图线程校验并提交优化结果。
class LoopClosure {
 public:
  using Publish = std::function<void(SubmapGraphResult)>;
  LoopClosure(const MappingConfig& config, Publish publish);
  ~LoopClosure();

  void Request(SubmapGraph graph);
  void Flush();
  std::vector<SubmapGraph::Edge> Edges(uint64_t generation);
  static bool Refine(SubmapGraph& graph, const MappingConfig& config);

 private:
  void Run();
  void Detect(const SubmapGraph& graph);
  static std::optional<SubmapGraphResult> Optimize(
      const SubmapGraph& graph, const std::vector<SubmapGraph::Edge>& edges,
      const MappingConfig& config,
      const std::vector<std::optional<SubmapGraph::Edge>>& adjacent = {});

  const MappingConfig config_;
  const Publish publish_;
  std::mutex mutex_;
  std::condition_variable changed_, idle_;
  std::optional<SubmapGraph> pending_;
  bool stopping_ = false, busy_ = false;
  uint64_t generation_ = 0;
  std::size_t next_sealed_ = 0;
  std::vector<SubmapGraph::Edge> edges_;
  std::thread thread_;
};

}  // namespace SLAM::Localization
