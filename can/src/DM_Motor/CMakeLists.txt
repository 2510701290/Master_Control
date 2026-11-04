# SPDX-License-Identifier: GPL-3.0
# Copyright (C) 2025-2026 Luo1imasi

# ============================================================================
#  达妙（DM）电机驱动 —— DM_Motor.hpp / DM_Motor.cpp
#  同时支持经典 CAN 与 CAN FD，所以两个传输库都链上；只用经典 CAN 的工程
#  也只是多链一个 libmotors_canfd.a，代价可以忽略。
# ============================================================================
add_library(dm_motor STATIC DM_Motor.cpp)
target_include_directories(dm_motor
  PUBLIC
  # 源码树：本目录（"DM_Motor.hpp"）与 src/（"protocol/can.hpp"）
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>
  # 安装后：include/（"DM_Motor.hpp" 与 "protocol/can.hpp" 都平铺在这里）
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(dm_motor PUBLIC motors_can motors_canfd ${PUBLIC_DEPENDENCIES})
