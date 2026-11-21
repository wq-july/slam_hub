#include "msf_node.h"
#include <exception>
#include <glog/logging.h>

int main(int argc, char **argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  int result = 0;
  try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SLAM::Localization::MSFNode>();
    // 多线程执行器 + 每个传感器的独立回调组：跨线程调度回调，
    // 单路传感器阻塞时只占用该组工作线，不影响其余传感器回调。
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &e) {
    LOG(ERROR) << "msf_node: " << e.what();
    result = 1;
  }
  // The node and SDK workers are destroyed before shutting down logging.
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  google::ShutdownGoogleLogging();
  return result;
}
