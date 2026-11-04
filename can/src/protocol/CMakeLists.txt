# SPDX-License-Identifier: GPL-3.0
# Copyright (C) 2025-2026 Luo1imasi
# Copyright (C) 2026 wentywenty
#
# 两个实现都在本目录，编成两个独立的静态库：
#   socket_can.cpp   -> libmotors_can.a     经典 CAN
#   socket_canfd.cpp -> libmotors_canfd.a   CAN FD
# 头文件只有一个：can.hpp（两个类都声明在里面）。
# 只做经典 CAN 的工程链 motors_can 就够，不必拖上 FD 的实现。

# 两个库的头文件搜索路径完全一致，抽出来避免改一处漏一处
set(CAN_PUBLIC_INCLUDE_DIRS
  PUBLIC
  # 源码树：本目录（"can.hpp"）、src/（"protocol/can.hpp"，供 #include "protocol/..." 使用）
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>
  # 安装后：include/（"protocol/can.hpp"）与 include/protocol/（"can_iso.hpp"）
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:include/protocol>
)

add_library(motors_can STATIC socket_can.cpp)
target_include_directories(motors_can ${CAN_PUBLIC_INCLUDE_DIRS})
target_link_libraries(motors_can PUBLIC ${PUBLIC_DEPENDENCIES})

add_library(motors_canfd STATIC socket_canfd.cpp)
target_include_directories(motors_canfd ${CAN_PUBLIC_INCLUDE_DIRS})
target_link_libraries(motors_canfd PUBLIC ${PUBLIC_DEPENDENCIES})

# add_subdirectory(ethercanfd)
# add_subdirectory(igh)
# add_subdirectory(soem)
