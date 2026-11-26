#include "modules/system/localization_system.h"

#include <cmath>
#include <utility>

#include "common/transform/reference_projector.hpp"
#include "modules/lidar/point_cloud_preprocessor.hpp"
#include "modules/system/loc_frontend.hpp"
#include "modules/system/recording/result_recorder.hpp"
#include "modules/system/visualizer/visualizer.hpp"

namespace SLAM::Localization {
VisualizationStatus LocSystem::visualization_status() const {
  return visualizer_->status();
}

LocSystem::LocSystem(const LocalizationConfig& config)
    : config_(config),
      reference_projection_(std::make_shared<ReferenceProjector>(
          config.reference_to_imu, config.gnss_to_imu.translation())),
      visualizer_(std::make_shared<Visualizer>(config.visualization,
                                               reference_projection_)),
      recorder_(std::make_shared<ResultRecorder>(config.recording,
                                                 reference_projection_)),
      observation_queue_(std::make_shared<TimeBuffer<Observation, std::multimap>>(
          1000, Observation::UpdatePriority)),
      loc_frontend_(std::make_unique<LocFrontEnd>(observation_queue_,
                                                  visualizer_, recorder_)) {
  point_cloud_preprocessor_ =
      std::make_unique<PointCloudPreprocessor>(config_.point_cloud_preprocess);
  if (!loc_frontend_->Init(config_))
    throw std::runtime_error("Failed to start localization frontend");
}

LocSystem::~LocSystem() {
  loc_frontend_.reset();
  visualizer_->Stop();
  if (!recorder_->Stop())
    LOG(ERROR) << "离线定位结果保存不完整，请检查 recording 目录和错误日志";
}

bool LocSystem::WorldAligned() const { return loc_frontend_->WorldAligned(); }
std::optional<SensorState> LocSystem::state() const {
  return loc_frontend_->state();
}
std::optional<SensorState> LocSystem::BootstrapState() const {
  return loc_frontend_->BootstrapState();
}
std::optional<SensorState> LocSystem::StateAt(uint64_t timestamp) const {
  return loc_frontend_->StateAt(timestamp);
}
std::optional<GnssDiagnostics> LocSystem::gnss_diagnostics() const {
  return loc_frontend_->gnss_diagnostics();
}
bool LocSystem::SetReference(ReferenceState reference) {
  reference_projection_->Observe(reference);
  const bool recorded = recorder_->LogReference(reference);
  return visualizer_->LogReference(reference) || recorded;
}

bool LocSystem::SetImu(const Imu& imu) {
  if (!loc_frontend_ || !loc_frontend_->SetImu(imu)) return false;
  return true;
}

bool LocSystem::SetGnss(const Gnss& gnss) {
  return loc_frontend_ && loc_frontend_->SetGnss(gnss);
}

bool LocSystem::SetImage(Image image) {
  if (!image.IsValid()) return false;
  // 外部内存包装的 Mat 没有引用计数所有者，需要先复制为 SDK 自有数据。
  if (!image.data.u) image.data = image.data.clone();
  auto snapshot = std::make_shared<const Image>(std::move(image));
  std::lock_guard<std::mutex> input_lock(media_input_mutex_);
  {
    std::lock_guard<std::mutex> lock(image_mutex_);
    latest_image_ = snapshot;
  }
  visualizer_->LogImage(snapshot);
  if (!point_cloud_preprocessor_->PushImageTimestamp(snapshot->meas_ts_ns)) {
    LOG_EVERY_T(WARNING, 2.0) << "图像时间戳重复或倒退，忽略其组帧锚点";
  }
  while (auto result = point_cloud_preprocessor_->Pop()) {
    auto point_cloud = std::make_shared<const PointCloud>(std::move(*result));
    {
      std::lock_guard<std::mutex> lock(point_cloud_mutex_);
      latest_point_cloud_ = point_cloud;
    }
    loc_frontend_->SetPointCloud(point_cloud);
    visualizer_->LogPointCloud(std::move(point_cloud), config_.lidar_to_imu);
  }
  return true;
}

bool LocSystem::SetPointCloud(PointCloud point_cloud) {
  std::lock_guard<std::mutex> input_lock(media_input_mutex_);
  // 预处理模块统一校验输入，避免系统层和模块各自遍历整帧点云。
  if (!point_cloud_preprocessor_->PushPointCloud(
          std::move(point_cloud), loc_frontend_->NeedsFullStaticReference()))
    return false;
  while (auto result = point_cloud_preprocessor_->Pop()) {
    auto snapshot = std::make_shared<const PointCloud>(std::move(*result));
    {
      std::lock_guard<std::mutex> lock(point_cloud_mutex_);
      latest_point_cloud_ = snapshot;
    }
    loc_frontend_->SetPointCloud(snapshot);
    visualizer_->LogPointCloud(std::move(snapshot), config_.lidar_to_imu);
  }
  return true;
}

std::shared_ptr<const Image> LocSystem::LatestImage() const {
  std::lock_guard<std::mutex> lock(image_mutex_);
  return latest_image_;
}

std::shared_ptr<const PointCloud> LocSystem::LatestPointCloud() const {
  std::lock_guard<std::mutex> lock(point_cloud_mutex_);
  return latest_point_cloud_;
}

bool LocSystem::SetCan(const Can& can) {
  return loc_frontend_ && loc_frontend_->SetCan(can);
}

}  // namespace SLAM::Localization
