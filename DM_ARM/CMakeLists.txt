# ─────────────────────────────────────────────────────────────────────────────
#  DM_ARM —— 达妙六轴机械臂 CAN-FD 主控（ROS 2 定时器节点）
#
#  没有任何写死的绝对路径：整个文件夹 copy 到别处照样能编。
#    项目根 = 本文件所在目录
#    源文件 = src/*.cpp 全自动收集（加/删 .cpp 不用改这个文件）
#    can 依赖 = $CAN_ROOT → ../can → ../../can（也可 -DCAN_ROOT=... 指定）
#
#  目录约定
#    inc/    *.hpp   已在 include path，直接 #include "xxx.hpp"
#    src/    *.cpp   全部编进 main 这一个可执行文件
#    ../can           传输层 + DM 电机驱动，编成静态库，只链接不重复编译
#
#  日常用法：./build.sh        等价于 source ROS → cmake → cmake --build
#  手写命令：cmake -S . -B build && cmake --build build -j
# ─────────────────────────────────────────────────────────────────────────────
cmake_minimum_required(VERSION 3.16)
project(master_main VERSION 0.1.0 LANGUAGES CXX)

# 项目根 = 本 CMakeLists 所在目录（不是调用 cmake 时的当前目录）
set(DM_ARM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")

# ── 一、编译选项 ──────────────────────────────────────────────────────────────
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)   # 给 clangd / VSCode IntelliSense 用

# 不指定就 Release：1ms 定时器 + 每帧解包，别用默认的空 build type
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Debug / Release / RelWithDebInfo" FORCE)
endif()

option(DM_ARM_WARNINGS "打开 -Wall -Wextra（不升级为错误）" ON)
option(DM_ARM_USE_CCACHE "有 ccache 时用它加速重复编译" OFF)
option(DM_ARM_AUTO_BUILD_CAN "缺少 can 静态库时自动去编译它" ON)

if(DM_ARM_USE_CCACHE AND NOT CMAKE_CXX_COMPILER_LAUNCHER)
    find_program(CCACHE_PROGRAM ccache)
    if(CCACHE_PROGRAM)
        set(CMAKE_CXX_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
    endif()
endif()

# ── 二、ROS 2 环境检查 ────────────────────────────────────────────────────────
# rclcpp 是 ament 包，没 source 时 find_package 会吐一大段 ament_package 找不到
# 的 Python 报错；这里先拦住，直接告诉你该敲什么。
if(NOT DEFINED ENV{AMENT_PREFIX_PATH} AND NOT DEFINED ENV{ROS_DISTRO})
    message(FATAL_ERROR
        "没检测到 ROS 2 环境（AMENT_PREFIX_PATH / ROS_DISTRO 都是空的）。\n"
        "  source /opt/ros/humble/setup.bash      # 先 source，再 cmake\n"
        "  ./build.sh                             # 或者直接跑脚本，脚本会自动 source")
endif()

# ── 三、can 依赖库在哪 ────────────────────────────────────────────────────────
# 优先级：-DCAN_ROOT=...  >  环境变量 $CAN_ROOT  >  ../can  >  ../../can
# 全部由项目根相对推导，换文件夹、换机器都不用改这个文件。
if(DEFINED CAN_ROOT)
    set(_can_candidates "")                       # 用户显式指定，直接用
elseif(DEFINED ENV{CAN_ROOT})
    set(_can_candidates "$ENV{CAN_ROOT}")
else()
    set(_can_candidates "")
endif()
list(APPEND _can_candidates
    "${DM_ARM_ROOT}/../can"
    "${DM_ARM_ROOT}/../../can")

set(_can_autodetect "")
foreach(_cand IN LISTS _can_candidates)
    if(_cand AND EXISTS "${_cand}/src/protocol/can.hpp")
        set(_can_autodetect "${_cand}")
        break()
    endif()
endforeach()
if(NOT _can_autodetect)
    set(_can_autodetect "${DM_ARM_ROOT}/../can")   # 找不到也先填默认值，好让报错可读
endif()

set(CAN_ROOT "${_can_autodetect}" CACHE PATH "can/ 源码目录（协议层 + DM 电机驱动）")
get_filename_component(CAN_ROOT "${CAN_ROOT}" ABSOLUTE)

if(NOT EXISTS "${CAN_ROOT}/src/protocol/can.hpp")
    string(REPLACE ";" "\n        " _can_tried "${_can_candidates}")
    message(FATAL_ERROR
        "找不到 ${CAN_ROOT}/src/protocol/can.hpp\n"
        "已尝试：\n        ${_can_tried}\n"
        "用 -DCAN_ROOT=<can 目录> 或环境变量指定，例如：\n"
        "  CAN_ROOT=/path/to/can ./build.sh\n"
        "  cmake -S . -B build -DCAN_ROOT=/path/to/can")
endif()

set(CAN_STATIC_LIBS
    "${CAN_ROOT}/build/src/protocol/libmotors_can.a"
    "${CAN_ROOT}/build/src/protocol/libmotors_canfd.a"
    "${CAN_ROOT}/build/src/DM_Motor/libdm_motor.a")

# 手动重编依赖：CMake 自己找不到这些 .a 的依赖关系，改了 can 的源码要显式重编
# 用 CMake 的构建工具直接编，不嵌套调用 cmake（避免占住同一个 build 目录）
add_custom_target(can
    COMMAND ${CMAKE_COMMAND} -S "${CAN_ROOT}" -B "${CAN_ROOT}/build"
            -DCMAKE_BUILD_TYPE=Release
    COMMAND ${CMAKE_COMMAND} --build "${CAN_ROOT}/build" --parallel
    COMMENT "重新编译 can 传输层 / DM 电机驱动"
    VERBATIM)

set(_can_missing "")
foreach(_lib IN LISTS CAN_STATIC_LIBS)
    if(NOT EXISTS "${_lib}")
        list(APPEND _can_missing "${_lib}")
    endif()
endforeach()

if(_can_missing)
    if(NOT DM_ARM_AUTO_BUILD_CAN)
        message(FATAL_ERROR
            "can 静态库还没编译：\n  ${_can_missing}\n"
            "先执行：cmake -S ${CAN_ROOT} -B ${CAN_ROOT}/build && cmake --build ${CAN_ROOT}/build -j")
    endif()
    message(STATUS "首次构建：can 静态库缺失，自动编译 ${CAN_ROOT}（只做一次）...")
    execute_process(
        COMMAND ${CMAKE_COMMAND} -S "${CAN_ROOT}" -B "${CAN_ROOT}/build"
                -DCMAKE_BUILD_TYPE=Release
        RESULT_VARIABLE _can_cfg_rc
        OUTPUT_VARIABLE _can_cfg_out
        ERROR_VARIABLE  _can_cfg_out
        OUTPUT_STRIP_TRAILING_WHITESPACE)
    if(NOT _can_cfg_rc EQUAL 0)
        message(FATAL_ERROR "配置 ${CAN_ROOT} 失败：\n${_can_cfg_out}")
    endif()
    execute_process(
        COMMAND ${CMAKE_COMMAND} --build "${CAN_ROOT}/build" --parallel
        RESULT_VARIABLE _can_build_rc
        OUTPUT_VARIABLE _can_build_out
        ERROR_VARIABLE  _can_build_out
        OUTPUT_STRIP_TRAILING_WHITESPACE)
    if(NOT _can_build_rc EQUAL 0)
        message(FATAL_ERROR "编译 ${CAN_ROOT} 失败：\n${_can_build_out}")
    endif()
    foreach(_lib IN LISTS _can_missing)
        if(NOT EXISTS "${_lib}")
            message(FATAL_ERROR "can 编完了但仍然找不到 ${_lib}，检查 ${CAN_ROOT}/build")
        endif()
    endforeach()
    message(STATUS "can 静态库就绪")
endif()

# ── 四、依赖 ─────────────────────────────────────────────────────────────────
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(fmt REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pinocchio REQUIRED)
if(POLICY CMP0167)
    cmake_policy(SET CMP0167 NEW)   # Boost 1.70+ 的 BoostConfig 新查找方式
endif()
# BoostConfig 默认 Boost_USE_DEBUG_RUNTIME=ON，在 Linux 上会拿 “release runtime”
# 的 .so 去匹配 debug runtime 变体，直接判 not found。这里关掉。
set(Boost_USE_DEBUG_RUNTIME OFF)
find_package(Boost COMPONENTS system REQUIRED)

# ── 五、源文件：src/*.cpp 全自动收集 ─────────────────────────────────────────
# CONFIGURE_DEPENDS：每次构建前重新 glob，新增/删除 .cpp 立即生效，
# 既不用改本文件也不用 --clean。代价是 IDE 与 code review 里看不到显式文件清单。
file(GLOB DM_ARM_SOURCES CONFIGURE_DEPENDS "${DM_ARM_ROOT}/src/*.cpp")
file(GLOB DM_ARM_HEADERS CONFIGURE_DEPENDS "${DM_ARM_ROOT}/inc/*.hpp")

if(NOT DM_ARM_SOURCES)
    message(FATAL_ERROR "${DM_ARM_ROOT}/src 下没有 .cpp，确认目录拷全了")
endif()
list(LENGTH DM_ARM_SOURCES _src_count)
list(LENGTH DM_ARM_HEADERS _hdr_count)
message(STATUS "自动收集：src/ ${_src_count} 个 .cpp，inc/ ${_hdr_count} 个 .hpp")

# ── 六、目标 ─────────────────────────────────────────────────────────────────
add_executable(main ${DM_ARM_SOURCES})

# 头文件只做 IDE 展示用（inc/ 里新加 .hpp 会被列出，不参与编译）
target_sources(main PRIVATE ${DM_ARM_HEADERS})
set_source_files_properties(${DM_ARM_HEADERS} PROPERTIES HEADER_FILE_ONLY TRUE)

target_include_directories(main PRIVATE
    "${DM_ARM_ROOT}/inc"
    "${CAN_ROOT}/src")

target_link_libraries(main PRIVATE
    ${CAN_STATIC_LIBS}
    rclcpp::rclcpp
    spdlog::spdlog
    fmt::fmt
    Boost::system
    Threads::Threads
    Eigen3::Eigen
    pinocchio::pinocchio)

if(DM_ARM_WARNINGS)
    target_compile_options(main PRIVATE -Wall -Wextra)
endif()

install(TARGETS main RUNTIME DESTINATION bin)

message(STATUS "───────────────────────────────────────────────")
message(STATUS " master_main  配置完成")
message(STATUS "   项目根    : ${DM_ARM_ROOT}")
message(STATUS "   CAN_ROOT  : ${CAN_ROOT}")
message(STATUS "   产物      : ${CMAKE_BINARY_DIR}/main")
message(STATUS "   编译      : cmake --build ${CMAKE_BINARY_DIR} -j$(nproc)")
message(STATUS "   运行      : ./run.sh     （自动 source ROS + sudo，见 README.md）")
message(STATUS "───────────────────────────────────────────────")
