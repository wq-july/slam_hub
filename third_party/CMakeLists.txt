option(MSFSLAM_WITH_RERUN "Build Rerun visualization support" ON)

if(MSFSLAM_WITH_RERUN)
  include(ExternalProject)
  include("${CMAKE_CURRENT_SOURCE_DIR}/archives/manifest.cmake")
  set(MSFSLAM_DEPENDENCY_CACHE "${PROJECT_SOURCE_DIR}/.cache/dependencies" CACHE PATH
      "Persistent third-party build cache")
  # 第三方独立配置，固定生成器；清理应用 build 或切换其生成器不再重编依赖。
  find_program(MSFSLAM_DEPENDENCY_NINJA ninja)
  if(MSFSLAM_DEPENDENCY_NINJA)
    set(dependency_generator Ninja)
  else()
    set(dependency_generator "Unix Makefiles")
  endif()
  string(SHA256 dependency_key
    "standalone-v1;rerun-0.43.2;arrow-18.0.0;${CMAKE_C_COMPILER};${CMAKE_CXX_COMPILER};${CMAKE_CXX_COMPILER_VERSION};${CMAKE_SYSTEM_NAME};${CMAKE_SYSTEM_PROCESSOR};${dependency_generator};${CMAKE_BUILD_TYPE};${CMAKE_C_FLAGS};${CMAKE_CXX_FLAGS};${CMAKE_CXX_FLAGS_RELWITHDEBINFO};${CMAKE_TOOLCHAIN_FILE};${MSFSLAM_FULL_DEBUG_INFO};${RERUN_USE_ASAN}")
  string(SUBSTRING "${dependency_key}" 0 16 dependency_key)
  set(dependency_root "${MSFSLAM_DEPENDENCY_CACHE}/rerun-${dependency_key}")
  set(dependency_build "${dependency_root}/build")
  set(arrow_prefix "${dependency_build}/sdk/arrow")
  file(MAKE_DIRECTORY "${MSFSLAM_DEPENDENCY_CACHE}" "${arrow_prefix}/include")
  file(WRITE "${MSFSLAM_DEPENDENCY_CACHE}/COLCON_IGNORE" "")
  # 覆盖旧构建缓存中的下载地址；正常构建只使用随项目保存的源码包。
  set(RERUN_ARROW_URL "${CMAKE_CURRENT_SOURCE_DIR}/archives/apache-arrow-18.0.0.tar.gz"
      CACHE STRING "Vendored Arrow source archive" FORCE)
  if(WIN32)
    set(sdk_library "${dependency_build}/sdk/rerun_sdk.lib")
    set(arrow_library "${arrow_prefix}/lib/arrow_static.lib")
    set(arrow_bundled "${arrow_prefix}/lib/arrow_bundled_dependencies.lib")
  else()
    set(sdk_library "${dependency_build}/sdk/librerun_sdk.a")
    set(arrow_library "${arrow_prefix}/lib/libarrow.a")
    set(arrow_bundled "${arrow_prefix}/lib/libarrow_bundled_dependencies.a")
  endif()
  ExternalProject_Add(msfslam_rerun
    PREFIX "${dependency_root}/project"
    SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/rerun_build"
    BINARY_DIR "${dependency_build}"
    DOWNLOAD_COMMAND ""
    UPDATE_COMMAND ""
    CMAKE_GENERATOR "${dependency_generator}"
    CMAKE_ARGS
      "-DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}"
      "-DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}"
      "-DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}"
      "-DCMAKE_C_FLAGS=${CMAKE_C_FLAGS}"
      "-DCMAKE_CXX_FLAGS=${CMAKE_CXX_FLAGS}"
      "-DCMAKE_CXX_FLAGS_RELWITHDEBINFO=${CMAKE_CXX_FLAGS_RELWITHDEBINFO}"
      "-DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE}"
      "-DMSFSLAM_FULL_DEBUG_INFO=${MSFSLAM_FULL_DEBUG_INFO}"
      "-DRERUN_USE_ASAN=${RERUN_USE_ASAN}"
    # 只检查第三方自身的增量依赖，不受应用头文件和 CMake 缓存清理影响。
    BUILD_COMMAND "${CMAKE_COMMAND}" --build <BINARY_DIR>
    BUILD_ALWAYS TRUE
    INSTALL_COMMAND ""
    BUILD_BYPRODUCTS "${sdk_library}" "${arrow_library}" "${arrow_bundled}"
    USES_TERMINAL_BUILD TRUE)

  add_library(rerun_sdk STATIC IMPORTED GLOBAL)
  add_dependencies(rerun_sdk msfslam_rerun)
  set_target_properties(rerun_sdk PROPERTIES
    IMPORTED_LOCATION "${sdk_library}"
    INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/rerun_cpp_sdk/src;${arrow_prefix}/include"
    INTERFACE_COMPILE_FEATURES cxx_std_17
    INTERFACE_COMPILE_DEFINITIONS ARROW_STATIC)
  # SDK 自带各平台 C 静态库；与独立构建保持相同的链接顺序和系统依赖。
  if(APPLE)
    set(rerun_c "${CMAKE_CURRENT_SOURCE_DIR}/rerun_cpp_sdk/lib/librerun_c__macos_arm64.a")
    set(platform_libraries "-framework CoreFoundation" "-framework IOKit" "-framework Security")
  elseif(WIN32)
    set(rerun_c "${CMAKE_CURRENT_SOURCE_DIR}/rerun_cpp_sdk/lib/rerun_c__win_x64.lib")
    set(platform_libraries crypt32 iphlpapi ncrypt netapi32 ntdll pdh powrprof psapi secur32 userenv ws2_32)
  else()
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
      set(rerun_arch arm64)
    elseif(CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
      set(rerun_arch x64)
    else()
      message(FATAL_ERROR "Unsupported Rerun C platform: ${CMAKE_SYSTEM_PROCESSOR}")
    endif()
    set(rerun_c "${CMAKE_CURRENT_SOURCE_DIR}/rerun_cpp_sdk/lib/librerun_c__linux_${rerun_arch}.a")
    find_package(Threads REQUIRED)
    set(platform_libraries m ${CMAKE_DL_LIBS} Threads::Threads)
  endif()
  if(NOT EXISTS "${rerun_c}")
    message(FATAL_ERROR "Missing bundled Rerun C library: ${rerun_c}")
  endif()
  target_link_libraries(rerun_sdk INTERFACE
    "${rerun_c}" "${arrow_library}" "${arrow_bundled}" ${platform_libraries})
  message(STATUS "Rerun/Arrow: offline sources, persistent independent build: ${dependency_build}")
endif()
