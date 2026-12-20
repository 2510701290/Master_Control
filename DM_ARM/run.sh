#!/usr/bin/env bash
# 运行 DM_ARM。
#
#   ./run.sh                    先 source ROS，再以 root 权限跑 build/main
#   ./run.sh --setcap           给 build/main 加 cap_net_admin,cap_net_raw，之后免 sudo
#   ./run.sh --check            只检查环境（ROS / 接口 / 权限），不启动
#
# 需要 root 的原因：main() 里的 MotorsSocketCAN(FD)::configure() 会执行
#   ip link set canX type can bitrate ... up
# 这是 CAP_NET_ADMIN 操作。用 --setcap 一次，之后就不用 sudo 了。
set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"
ROOT="$(pwd)"

BIN="$ROOT/build/main"
CHECK_ONLY=0
SETCAP=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --check)   CHECK_ONLY=1 ;;
        --setcap)  SETCAP=1 ;;
        -h|--help) sed -n '2,10p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        --)        shift; break ;;
        *)         break ;;   # 其余参数原样交给程序
    esac
    shift
done

# ── 1. ROS 2 环境 ────────────────────────────────────────────────────────────
echo "==> 目录 : $ROOT"
if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
    ROS_SETUP_FILE="${ROS_SETUP:-}"
    if [[ -z "$ROS_SETUP_FILE" ]]; then
        for f in /opt/ros/*/setup.bash; do
            [[ -e "$f" ]] && ROS_SETUP_FILE="$f"
        done
    fi
    if [[ -n "$ROS_SETUP_FILE" ]]; then
        # ROS 的 setup.bash 里有未定义变量，先关掉 -u 再 source
        set +u
        # shellcheck disable=SC1090
        source "$ROS_SETUP_FILE"
        set -u
        echo "==> ROS  : ${ROS_DISTRO:-?}（$ROS_SETUP_FILE）"
    else
        echo "找不到 ROS 2 环境，用 ROS_SETUP=/path/to/setup.bash 指定" >&2
        exit 1
    fi
fi

if [[ ! -x "$BIN" ]]; then
    echo "还没有 $BIN，先编译：./build.sh" >&2
    exit 1
fi

# ── 2. 网卡检查（main 里写死了 can0 / can1）─────────────────────────────────
check_ifaces() {
    local missing=0
    for iface in can0 can1; do
        if ip link show "$iface" >/dev/null 2>&1; then
            echo "==> 网卡 : $iface 存在（$(ip -details link show "$iface" | sed -n 's/.*state \([A-Z]*\).*/\1/p' | head -1)）"
        else
            echo "==> 网卡 : $iface 不存在" >&2
            missing=1
        fi
    done
    return $missing
}

if check_ifaces; then
    MISSING=0
else
    MISSING=1
fi

priv() {
    if [[ $EUID -eq 0 ]]; then "$@"; else sudo "$@"; fi
}

# USB-CAN 重新枚举：最多 3 次，每次间隔 1 秒
# 参考 Z_Gimbal/userpy/USB_RESET.py：对 1d50:606f 设备执行 USB reset
try_usb_reenum() {
    local i
    for i in 1 2 3; do
        if ip link show can0 >/dev/null 2>&1 && ip link show can1 >/dev/null 2>&1; then
            return 0
        fi
        echo "==> USB-CAN 重新枚举 ($i/3) ..."

        # 先确保 gs_usb 驱动已加载
        if command -v modprobe >/dev/null 2>&1; then
            priv modprobe gs_usb >/dev/null 2>&1 || true
        fi

        # 设备还在 lsusb 里时，软复位触发重新枚举；没枚举出来则脚本会 not found
        if python3 -c 'import usb.core' >/dev/null 2>&1; then
            priv python3 - <<'PY' >/dev/null 2>&1 || true
import usb.core
dev = usb.core.find(idVendor=0x1D50, idProduct=0x606F)
if dev is not None:
    dev.reset()
PY
        elif [[ -f /home/rm/Desktop/Z_Gimbal/userpy/USB_RESET.py ]]; then
            priv python3 /home/rm/Desktop/Z_Gimbal/userpy/USB_RESET.py >/dev/null 2>&1 || true
        fi

        sleep 1
    done
    ip link show can0 >/dev/null 2>&1 && ip link show can1 >/dev/null 2>&1
}

if [[ $MISSING -ne 0 && $CHECK_ONLY -eq 0 ]]; then
    if try_usb_reenum; then
        echo "==> USB-CAN 重新枚举成功"
        if check_ifaces; then
            MISSING=0
        else
            MISSING=1
        fi
    else
        echo "==> USB-CAN 重新枚举失败（3 次）" >&2
    fi
fi

if [[ $MISSING -ne 0 ]]; then
    cat >&2 <<'EOF'
    接上 USB-CAN / 加载驱动后接口才会出现（常见做法）：
      lsusb                          # 确认硬件在
      sudo modprobe gs_usb           # 大疆/周立功等常见 CAN 适配器
      sudo ip link set can0 up type can bitrate 1000000
    注意：若 lsusb 里完全没有 1d50:606f，说明 USB 没枚举成功（如掉到
    full-speed 报 -71），软件 reset 找不到设备，请拔插 USB-C 或断电重上电。
    程序自己也会 configure()，这里只做提示。
EOF
fi

# ── 3. 权限 ──────────────────────────────────────────────────────────────────
HAS_CAP=0
if command -v getcap >/dev/null 2>&1; then
    if getcap "$BIN" 2>/dev/null | grep -q 'cap_net_admin'; then
        HAS_CAP=1
    fi
fi

if [[ $SETCAP -eq 1 ]]; then
    sudo setcap cap_net_admin,cap_net_raw+ep "$BIN"
    echo "==> 已加权限：$(getcap "$BIN" 2>/dev/null || echo 'ok')，以后 ./run.sh 不用 sudo"
    HAS_CAP=1
fi

if [[ $CHECK_ONLY -eq 1 ]]; then
    echo "==> 检查完成（未启动）"
    exit 0
fi

# ── 4. 启动 ──────────────────────────────────────────────────────────────────
if [[ $HAS_CAP -eq 1 ]]; then
    echo "==> 启动 : $BIN（带 CAP_NET_ADMIN，免 sudo）"
    exec "$BIN" "$@"
elif [[ $EUID -eq 0 ]]; then
    echo "==> 启动 : $BIN（已是 root）"
    exec "$BIN" "$@"
else
    echo "==> 启动 : sudo -E $BIN $*"
    sudo -E "$BIN" "$@" || {
        rc=$?
        cat >&2 <<EOF
启动失败（退出码 $rc）。sudo 不可用时可以：
  sudo ./run.sh          # 整个脚本提权（脚本内部会自己 source ROS）
  ./run.sh --setcap      # 一次授权，之后普通用户直接跑
EOF
        exit $rc
    }
fi
