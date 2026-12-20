# SPDX-License-Identifier: GPL-3.0
# ============================================================================
#  大疆 RoboMaster（RM）电机驱动 —— RM_Motor.hpp / RM_Motor.cpp
#  经典 CAN（1 Mbps），只依赖 motors_can，不需要 CAN FD。
# ============================================================================
add_library(rm_motor STATIC RM_Motor.cpp)
target_include_directories(rm_motor
  PUBLIC
  # 源码树：本目录（"RM_Motor.hpp"）与 src/（"protocol/can.hpp"）
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>
  # 安装后：include/（"RM_Motor.hpp" 与 "protocol/can.hpp" 都平铺在这里）
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(rm_motor PUBLIC motors_can ${PUBLIC_DEPENDENCIES})
