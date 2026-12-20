#!/usr/bin/env bash
# 把指定网卡配置成经典 CAN 1 Mbps（默认 can2，sample-point 0.8）并 up。
# 用法:
#   sudo ./setup_can_1m.sh [interface] [bitrate] [sample_point]
# 例:
#   sudo ./setup_can_1m.sh can2
#   sudo ./setup_can_1m.sh can2 1000000 0.8
set -euo pipefail

IFACE="${1:-can2}"
BITRATE="${2:-1000000}"
SAMPLE_POINT="${3:-0.8}"

if ! command -v ip >/dev/null 2>&1; then
    echo "找不到 ip 命令" >&2
    exit 1
fi

if ! ip link show "$IFACE" >/dev/null 2>&1; then
    echo "网卡 $IFACE 不存在（USB-CAN 适配器是否连接/枚举成功？）" >&2
    echo "查看: lsusb; ls /sys/class/net" >&2
    exit 1
fi

if [[ $EUID -ne 0 ]]; then
    echo "需要 root 权限，请用: sudo $0 $IFACE $BITRATE $SAMPLE_POINT" >&2
    exit 1
fi

ip link set "$IFACE" down || true
if [[ -n "$SAMPLE_POINT" ]]; then
    ip link set "$IFACE" type can bitrate "$BITRATE" sample-point "$SAMPLE_POINT"
else
    ip link set "$IFACE" type can bitrate "$BITRATE"
fi
ip link set "$IFACE" up

echo "==> $IFACE 已配置为经典 CAN ${BITRATE} bps"
ip -details -s link show "$IFACE"
