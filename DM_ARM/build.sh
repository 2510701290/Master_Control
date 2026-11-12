#!/usr/bin/env bash
# 一键编译 DM_ARM（脚本自己找项目根，随便搬到哪个目录都能跑）。
#
#   ./build.sh              增量编译（首次会自动编译 ../can 的静态库）
#   ./build.sh --clean      删掉 build/ 从头编
#   ./build.sh --debug      Debug 版（-g，性能会掉，只在排查问题时用）
#   ./build.sh --can        强制重编 can 依赖库再编本项目
#   ./build.sh -j 4         指定并行度（默认 nproc）
#
# 编译成功后会尝试恢复 build/main 的 file capabilities（重新链接会清空它们）：
#   cap_net_admin,cap_net_raw,cap_sys_nice,cap_ipc_lock+ep
#   · cap_net_admin/net_raw : 配置 CAN 接口 + 打开 raw socket
#   · cap_sys_nice          : SCHED_FIFO / SCHED_DEADLINE（否则 EPERM）
#   · cap_ipc_lock          : mlockall（否则 ENOMEM）
# 需要免密 sudo；不想自动设置就 NO_SETCAP=1 ./build.sh
#
# 环境变量：
#   ROS_SETUP=/opt/ros/humble/setup.bash   指定 ROS 环境脚本
#   CAN_ROOT=/path/to/can                  指定 can 源码目录
#                                          （不给就按 ../can → ../../can 自动找）
#   NO_SETCAP=1                            跳过最后的 setcap 步骤
set -euo pipefail

# 项目根 = 本脚本所在目录：复制整个文件夹到别处也能直接 ./build.sh
ROOT="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
cd "$ROOT"

BUILD_TYPE=Release
JOBS="$(nproc)"
CLEAN=0
REBUILD_CAN=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --clean)   CLEAN=1 ;;
        --debug)   BUILD_TYPE=Debug ;;
        --can)     REBUILD_CAN=1 ;;
        -j)        JOBS="${2:?'-j 后面要跟并行度'}"; shift ;;
        -j*)       JOBS="${1#-j}" ;;
        -h|--help) sed -n '2,/^set -euo pipefail$/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)         echo "未知参数：$1（-h 看用法）" >&2; exit 2 ;;
    esac
    shift
done

echo "==> 目录 : $ROOT"

# ── 1. ROS 2 环境：rclcpp 只能靠 source 才能被 find_package 找到 ──────────────
if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
    if [[ -n "${ROS_SETUP:-}" ]]; then
        ROS_SETUP_FILE="$ROS_SETUP"
    else
        ROS_SETUP_FILE=""
        for f in /opt/ros/*/setup.bash; do
            [[ -e "$f" ]] && ROS_SETUP_FILE="$f"
        done
        if [[ -z "$ROS_SETUP_FILE" && -n "${ROS_DISTRO:-}" && -e "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
            ROS_SETUP_FILE="/opt/ros/$ROS_DISTRO/setup.bash"
        fi
    fi
    if [[ -z "$ROS_SETUP_FILE" ]]; then
        echo "找不到 ROS 2 环境（/opt/ros/*/setup.bash）。" >&2
        echo "手动指定：ROS_SETUP=/path/to/setup.bash ./build.sh" >&2
        exit 1
    fi
    # ROS 的 setup.bash 里有未定义变量，先关掉 -u 再 source（否则 set -u 会直接退出）
    set +u
    # shellcheck disable=SC1090
    source "$ROS_SETUP_FILE"
    set -u
    echo "==> ROS  : ${ROS_DISTRO:-?}（$ROS_SETUP_FILE）"
else
    echo "==> ROS  : ${ROS_DISTRO:-已 source}（沿用当前环境）"
fi

# ── 2. 清不清理 / 用哪个生成器 ───────────────────────────────────────────────
if [[ $CLEAN -eq 1 ]]; then
    echo "==> 清理 : build/"
    rm -rf build
fi

# 已有缓存就沿用里面的生成器（否则 cmake 会抱怨 generator 冲突）；
# 全新配置时优先 ninja，它比 make 快不少
GEN_ARGS=()
if [[ ! -f build/CMakeCache.txt ]] && command -v ninja >/dev/null 2>&1; then
    GEN_ARGS=(-G Ninja)
fi

# CAN_ROOT 走环境变量透传给 CMake（CMakeLists 里会读 $ENV{CAN_ROOT}），
# 不给就让 CMake 按 ../can → ../../can 自动找，这里什么都不用传。
if [[ -n "${CAN_ROOT:-}" ]]; then
    export CAN_ROOT
    echo "==> CAN  : $CAN_ROOT   （建议写绝对路径）"
fi

# ── 3. 配置 + 编译 ───────────────────────────────────────────────────────────
echo "==> 配置 : ${BUILD_TYPE}"
cmake -S . -B build "${GEN_ARGS[@]}" -DCMAKE_BUILD_TYPE="$BUILD_TYPE"

if [[ $REBUILD_CAN -eq 1 ]]; then
    echo "==> 依赖 : 重编 can"
    cmake --build build --target can
fi

echo "==> 编译 : -j$JOBS"
cmake --build build --parallel "$JOBS"

# ── 4. 恢复 file capabilities ────────────────────────────────────────────────
# 重新链接会把 build/main 变成新文件，之前 setcap 设置的能力随之消失。
# 丢了的症状：sched_setattr(SCHED_DEADLINE)/FIFO 报 EPERM、mlockall 报 ENOMEM。
CAPS="cap_net_admin,cap_net_raw,cap_sys_nice,cap_ipc_lock+ep"
BIN="$ROOT/build/main"

if [[ -n "${NO_SETCAP:-}" ]]; then
    echo "==> 权限 : 跳过（NO_SETCAP 已设置）"
elif ! command -v setcap >/dev/null 2>&1; then
    echo "==> 权限 : 跳过（没装 setcap，可 apt install libcap2-bin）"
elif [[ ! -f "$BIN" ]]; then
    echo "==> 权限 : 跳过（找不到 $BIN）"
elif sudo -n setcap "$CAPS" "$BIN" 2>/dev/null; then
    echo "==> 权限 : $(getcap "$BIN" 2>/dev/null || echo "$CAPS")"
else
    echo
    echo "!! 设置 file capabilities 失败（sudo 需要密码或不可用），请手动执行一次："
    echo "     sudo setcap $CAPS $BIN"
    echo "   否则运行时会缺 CAP_SYS_NICE / CAP_IPC_LOCK："
    echo "     · SCHED_FIFO / SCHED_DEADLINE -> EPERM"
    echo "     · mlockall                    -> ENOMEM"
    echo
fi

echo
echo "==> 完成 : $ROOT/build/main"
echo "    运行 : ./run.sh"
