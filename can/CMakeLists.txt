# SPDX-License-Identifier: GPL-3.0
# Copyright (C) 2025-2026 Luo1imasi
#
# A_Master_Control_2 —— 可调度的 CAN / CAN-FD 传输层 + 达妙 DM 电机驱动
#   目标：motors_can（经典 CAN 2.0）、motors_canfd（CAN FD）、dm_motor（达妙 DM）
cmake_minimum_required(VERSION 3.12)

file(READ "package.xml" PACKAGE_XML_CONTENT)
string(REGEX MATCH "<version>([0-9\\.]+)</version>" _ ${PACKAGE_XML_CONTENT})
project(a_master_control_2 VERSION ${CMAKE_MATCH_1})

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")
if(NOT CMAKE_CROSSCOMPILING)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=native")
endif()
# 注意：这里故意**不** set(CMAKE_CXX_COMPILER_LAUNCHER ccache)。
#   ccache 4.x 把临时目录放在 $XDG_RUNTIME_DIR（容器/CI 里常是只读挂载），
#   一旦写不进去就报 `ccache: error: Failed to create temporary file ... Read-only file system`
#   并使整个 make 失败。本项目只有 3 个 .cpp，本来也不需要缓存。
#   想用就显式给：cmake .. -DCMAKE_CXX_COMPILER_LAUNCHER=ccache
#   （临时目录只读时再补 CCACHE_TEMPDIR=$PWD/.ccache-tmp）
#   因为 CMakeLists 不再覆盖它，-D 传进来就能生效。


set(THREADS_PREFER_PTHREAD_FLAG ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_BUILD_TYPE Release)

find_package(ament_cmake QUIET)
find_package(Boost COMPONENTS system)
find_package(spdlog REQUIRED)
find_package(fmt REQUIRED)

# 传输层只需要这些；Eigen / Python / pybind11 都是电机驱动和 pybind 模块的依赖，已随驱动一起移除
set(PUBLIC_DEPENDENCIES
    fmt::fmt spdlog::spdlog ${Boost_LIBRARIES} pthread)

add_subdirectory(src)

# ------------------------------------------------------------------ 头文件安装
# 全部对外头都平铺到 include/protocol/：can.hpp 里写的
# #include "protocol/can_iso.hpp" 在安装后靠 -I include 同样解析得到。
install(FILES
  src/protocol/can.hpp          # ★ 唯一对外头：两个类都在这里
  src/protocol/can_iso.hpp
  src/protocol/canfd_iso.hpp
  src/protocol/ethercat_iso.hpp
  DESTINATION include/protocol
)

# 电机驱动头：平铺到 include/，下游 #include "DM_Motor.hpp" / "RM_Motor.hpp" 即可
install(FILES src/DM_Motor/DM_Motor.hpp DESTINATION include)
install(FILES src/RM_Motor/RM_Motor.hpp DESTINATION include)

install(TARGETS motors_can motors_canfd dm_motor rm_motor
  EXPORT a_master_control_2-targets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(EXPORT a_master_control_2-targets
  FILE a_master_control_2Targets.cmake
  NAMESPACE a_master_control_2::
  DESTINATION lib/cmake/a_master_control_2
)

include(CMakePackageConfigHelpers)

write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/a_master_control_2ConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY AnyNewerVersion
)

configure_package_config_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/a_master_control_2Config.cmake.in"
  "${CMAKE_CURRENT_BINARY_DIR}/a_master_control_2Config.cmake"
  INSTALL_DESTINATION lib/cmake/a_master_control_2
)

install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/a_master_control_2Config.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/a_master_control_2ConfigVersion.cmake"
  DESTINATION lib/cmake/a_master_control_2
)

if(ament_cmake_FOUND)
    ament_export_libraries(motors_can motors_canfd dm_motor rm_motor)
    ament_export_include_directories(include)
    ament_package()
endif()

# ============================================================================
#  §调度示例
#  可选目标，默认不编；想编就 -DBUILD_SCHEDULER_DEMO=ON
# ============================================================================
option(BUILD_SCHEDULER_DEMO "Build the scheduler demo (examples/scheduler_demo.cpp)" OFF)
if(BUILD_SCHEDULER_DEMO)
    add_executable(scheduler_demo examples/scheduler_demo.cpp)
    target_include_directories(scheduler_demo PRIVATE src src/protocol)
    target_link_libraries(scheduler_demo PRIVATE ${PUBLIC_DEPENDENCIES}
        motors_can motors_canfd)
endif()

# ============================================================================
#  §达妙电机示例
#  可选目标，默认不编；想编就 -DBUILD_DM_MOTOR_DEMO=ON
# ============================================================================
option(BUILD_DM_MOTOR_DEMO "Build the DM motor demo (examples/dm_motor_demo.cpp)" OFF)
if(BUILD_DM_MOTOR_DEMO)
    add_executable(dm_motor_demo examples/dm_motor_demo.cpp)
    target_link_libraries(dm_motor_demo PRIVATE dm_motor ${PUBLIC_DEPENDENCIES})
endif()
