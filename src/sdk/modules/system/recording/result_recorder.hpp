#pragma once

#include <map>
#include <memory>
#include <string>

#include "common/config/recording_config.hpp"
#include "common/fusion_diagnostics.hpp"
#include "common/reference.hpp"
#include "common/sensor/point_cloud.hpp"
#include "common/state.hpp"
#include "modules/map/submap_manager.hpp"

namespace SLAM::Localization {
class ReferenceProjector;
// 与 Rerun 独立的结果存储。队列满时背压，不丢位姿、真值或地图贡献。
class ResultRecorder {
 public:
  ResultRecorder(const RecordingConfig& config,
                 std::shared_ptr<ReferenceProjector> projection = {});
  ~ResultRecorder();
  ResultRecorder(const ResultRecorder&) = delete;
  ResultRecorder& operator=(const ResultRecorder&) = delete;
  bool enabled() const;
  const std::string& directory() const;
  bool BeginSession(const SensorState& enu_state);
  bool LogStates(const std::map<uint64_t, SensorState>& states,
                 uint64_t changed_from, uint64_t stable_before);
  bool LogReference(const ReferenceState& reference);
  bool LogMapFrame(uint64_t timestamp,
                   std::shared_ptr<const PointCloud::PclCloud> local_cloud);
  bool LogSubmap(SubmapUpdate submap);
  bool LogGnssDiagnostics(const GnssDiagnostics& diagnostics);
  bool FinalizeMap(SubmapGraph graph, const MappingConfig& mapping);
  static bool RefineRecordedMap(const std::string& session_directory);
  bool EndSession();
  // 排空队列、补写最后的位姿和地图，失败返回 false；可重复调用。
  bool Stop();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace SLAM::Localization
