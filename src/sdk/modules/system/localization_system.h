#pragma once
#include <glog/logging.h>

#include <algorithm>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>

#include "common/config/config.hpp"
#include "common/fusion_diagnostics.hpp"
#include "common/reference.hpp"
#include "common/sensor/can.hpp"
#include "common/sensor/gnss.hpp"
#include "common/sensor/image.hpp"
#include "common/sensor/imu.hpp"
#include "common/sensor/point_cloud.hpp"
#include "common/state.hpp"
#include "modules/system/visualizer/visualizer.hpp"

namespace SLAM::Localization {
struct LocalizationConfig;
class PointCloudPreprocessor;
class LocFrontEnd;
class ReferenceProjector;
class ResultRecorder;
struct Observation;
template <typename T, template <typename...> class Container>
class TimeBuffer;

// SDK 入口：调度图像和点云预处理，并持有定位前端。
class LocSystem {
 public:
  explicit LocSystem(const LocalizationConfig& config);
  ~LocSystem();
  LocSystem(const LocSystem&) = delete;             // 禁止拷贝构造
  LocSystem& operator=(const LocSystem&) = delete;  // 禁止赋值构造

  bool SetImu(const Imu& imu);

  bool SetCan(const Can& can);

  bool SetGnss(const Gnss& gnss);
  // state()/StateAt() 只输出 ENU 状态；世界对齐完成前返回空值。
  bool WorldAligned() const;
  std::optional<SensorState> state() const;
  std::optional<SensorState> StateAt(uint64_t timestamp) const;
  std::optional<GnssDiagnostics> gnss_diagnostics() const;
  // 初始化期间返回尚未收敛的 ENU 状态种子；正式状态仍须等待联合优化通过。
  std::optional<SensorState> BootstrapState() const;
  bool SetImage(Image image);
  // 接收原始 PCL 点云，统一执行预处理；返回 true 表示输入已接收。
  // 本次调用或后续图像输入都可能触发新窗口输出。
  bool SetPointCloud(PointCloud point_cloud);
  // 获取完整图像及预处理后的最新点云，不受显示降采样影响。
  // 共享数据只读使用；修改图像前应先 clone()。
  std::shared_ptr<const Image> LatestImage() const;
  std::shared_ptr<const PointCloud> LatestPointCloud() const;
  bool SetReference(ReferenceState reference);
  VisualizationStatus visualization_status() const;

  // 与前端共享同一个线程安全队列；只应有一个消费者。
  // 外部观测模型统一使用 ENU。
  std::shared_ptr<TimeBuffer<Observation, std::multimap>> observation_queue() const {
    return observation_queue_;
  }

 private:
  LocalizationConfig config_;
  std::shared_ptr<ReferenceProjector> reference_projection_;
  std::shared_ptr<Visualizer> visualizer_;
  std::shared_ptr<ResultRecorder> recorder_;
  std::shared_ptr<TimeBuffer<Observation, std::multimap>> observation_queue_;
  std::unique_ptr<LocFrontEnd> loc_frontend_;
  mutable std::mutex image_mutex_;
  // 串行保护图像与点云预处理，不阻塞滤波状态递推。
  std::mutex media_input_mutex_;
  std::unique_ptr<PointCloudPreprocessor> point_cloud_preprocessor_;
  mutable std::mutex point_cloud_mutex_;
  std::shared_ptr<const Image> latest_image_;
  std::shared_ptr<const PointCloud> latest_point_cloud_;
};
}  // namespace SLAM::Localization
