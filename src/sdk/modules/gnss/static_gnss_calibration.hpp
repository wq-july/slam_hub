#pragma once
#include <map>
#include <optional>

#include "common/config/config.hpp"
#include "common/running_statistics.hpp"

namespace SLAM::Localization {

bool IsInitializationFix(const Gnss& fix, const InitializationConfig& config);
bool SetInitializationOrigin(const Gnss& fix);

struct StaticGnssEstimate {
  Eigen::Vector3d offset_enu_m = Eigen::Vector3d::Zero();
  Eigen::Vector3d std_enu_m = Eigen::Vector3d::Zero();
  size_t samples = 0;
  bool has_surveyed_reference = false;
};
struct StaticGnssSnapshot {
  std::optional<Gnss> origin;
  std::map<GnssStatus, StaticGnssEstimate> estimates;
  std::optional<Eigen::Vector3d> antenna_mean_enu;
  Eigen::Vector3d antenna_std_enu = Eigen::Vector3d::Zero();
};

class StaticGnssCalibration {
 public:
  void Add(const Gnss& fix, const InitializationConfig& limits);
  StaticGnssSnapshot Snapshot(const InitializationConfig& limits) const;
  void FinishOrigin(const InitializationConfig& limits);

 private:
  struct Statistics {
    RunningStatistics<3> position;
    uint64_t first = 0, last = 0;
  };
  std::optional<Gnss> origin_candidate_, origin_anchor_, gnss_reference_;
  size_t origin_good_ = 0;
  uint64_t origin_last_ = 0;
  std::map<GnssStatus, Statistics> gnss_;
  RunningStatistics<3> antenna_;
};

}  // namespace SLAM::Localization
