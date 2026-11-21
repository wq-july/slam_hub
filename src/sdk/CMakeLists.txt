find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Ceres 2.1 REQUIRED)
find_package(glog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(PCL 1.10 REQUIRED COMPONENTS common filters io)
add_subdirectory(modules/system/visualizer)

# ROS-independent implementation. Add new SDK source files here.
add_library(msf_core SHARED
  modules/imu/preintegration.cpp
  modules/lidar/lidar_processor.cpp
  modules/lidar/structural_gravity.cpp
  modules/lidar/lidar_worker.cpp
  modules/lidar/static_lidar_calibration.cpp
  modules/initialization/initialization_optimizer.cpp
  modules/imu/predictor.cpp
  modules/filter/filter.cpp
  modules/gnss/gnss_processor.cpp
  modules/wheel/wheel_processor.cpp
  modules/imu/stationary_detector.cpp
  modules/map/submap_manager.cpp
  modules/map/local_map_view.cpp
  modules/map/map_worker.cpp
  modules/initialization/initializer.cpp
  modules/initialization/static_initializer.cpp
  modules/initialization/motion_initializer.cpp
  modules/initialization/initialization_aligner.cpp
  modules/system/loc_frontend.cpp
  modules/system/localization_system.cpp
  modules/system/recording/result_recorder.cpp
  modules/lidar/point_cloud_preprocessor.cpp
  modules/map/voxel_map.cpp
  modules/map/neighborhood_covariance.cpp
  common/observation.cpp
  common/config/config_loader.cpp
  common/tools/time/time.cpp
  common/tools/time/timer.cpp
  common/tools/signal/signal_handler.cpp
  common/transform/coordinate.cpp
  common/transform/reference_projector.cpp)
target_compile_features(msf_core PUBLIC cxx_std_17)
option(MSFSLAM_PRECOMPILE_HEADERS "Precompile common Eigen headers" ON)
if(MSFSLAM_PRECOMPILE_HEADERS)
  target_precompile_headers(msf_core PRIVATE <Eigen/Core> <Eigen/Geometry> <Eigen/Cholesky> <Eigen/Eigenvalues>)
endif()
set_target_properties(msf_core PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
target_include_directories(msf_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(msf_core PUBLIC Eigen3::Eigen glog::glog opencv_core pcl_common
  PRIVATE Ceres::ceres pcl_filters pcl_io yaml-cpp::yaml-cpp msf_visualizer ${CMAKE_DL_LIBS})

option(MSFSLAM_BUILD_ALGORITHM_CHECKS "Build standalone numerical algorithm checks" OFF)
if(MSFSLAM_BUILD_ALGORITHM_CHECKS)
  add_executable(msf_stationary_map_check ${PROJECT_SOURCE_DIR}/scripts/dev/checks/stationary_map_check.cpp)
  target_link_libraries(msf_stationary_map_check PRIVATE msf_core pcl_io)
  add_executable(msf_geodesy_check ${PROJECT_SOURCE_DIR}/scripts/dev/checks/geodesy_check.cpp)
  target_link_libraries(msf_geodesy_check PRIVATE msf_core)
  add_executable(msf_lio_check ${PROJECT_SOURCE_DIR}/scripts/dev/checks/lio_check.cpp)
  target_link_libraries(msf_lio_check PRIVATE msf_core)
  add_executable(msf_recording_check ${PROJECT_SOURCE_DIR}/scripts/dev/checks/recording_check.cpp)
  target_link_libraries(msf_recording_check PRIVATE msf_core pcl_io)
  add_executable(msf_static_map_check ${PROJECT_SOURCE_DIR}/scripts/dev/checks/static_map_check.cpp)
  target_link_libraries(msf_static_map_check PRIVATE msf_core)
  if(MSFSLAM_WITH_RERUN AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(msf_visualizer_io_check
      ${PROJECT_SOURCE_DIR}/scripts/dev/checks/visualizer_io_check.cpp
      common/transform/coordinate.cpp common/transform/reference_projector.cpp)
    target_link_libraries(msf_visualizer_io_check PRIVATE msf_visualizer rerun_sdk glog::glog)
    target_link_options(msf_visualizer_io_check PRIVATE
      -Wl,--wrap=rr_recording_stream_connect_grpc
      -Wl,--wrap=rr_recording_stream_flush_blocking
      -Wl,--wrap=rr_recording_stream_log)
  endif()
endif()
