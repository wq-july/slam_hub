cmake_minimum_required(VERSION 3.22)
project(msfslam LANGUAGES C CXX)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 保留 -O2 和调试行号；完整局部变量调试信息可按需开启。
option(MSFSLAM_FULL_DEBUG_INFO "Keep full debug information in RelWithDebInfo" OFF)
if(NOT MSFSLAM_FULL_DEBUG_INFO AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options($<$<CONFIG:RelWithDebInfo>:-g1>)
endif()
find_program(MSFSLAM_CCACHE ccache)
if(MSFSLAM_CCACHE)
  if(NOT CMAKE_CXX_COMPILER_LAUNCHER)
    set(CMAKE_CXX_COMPILER_LAUNCHER "${MSFSLAM_CCACHE}")
  endif()
  if(NOT CMAKE_C_COMPILER_LAUNCHER)
    set(CMAKE_C_COMPILER_LAUNCHER "${MSFSLAM_CCACHE}")
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GnssPvt.msg" "msg/ObdSpeed.msg" "msg/WheelEncoder.msg" "msg/NavinstGpsFix.msg"
  "msg/NavinstReference.msg" DEPENDENCIES std_msgs)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
add_subdirectory(third_party)
add_subdirectory(src/sdk)

# Add new hub source files here.
add_executable(msf_node src/main.cpp src/msf_node.cpp)
target_compile_features(msf_node PRIVATE cxx_std_17)
target_include_directories(msf_node PRIVATE include)
ament_target_dependencies(msf_node rclcpp ament_index_cpp sensor_msgs nav_msgs)
rosidl_get_typesupport_target(pvt_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(msf_node msf_core opencv_imgcodecs opencv_imgproc "${pvt_typesupport}")

if(MSFSLAM_BUILD_ALGORITHM_CHECKS)
  add_executable(msf_lio_replay scripts/dev/checks/lio_replay.cpp)
  target_include_directories(msf_lio_replay PRIVATE include)
  ament_target_dependencies(msf_lio_replay rclcpp sensor_msgs nav_msgs)
  target_link_libraries(msf_lio_replay msf_core opencv_imgcodecs opencv_imgproc "${pvt_typesupport}")
endif()

install(TARGETS msf_core LIBRARY DESTINATION lib)
install(TARGETS msf_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
