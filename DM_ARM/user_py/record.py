#!/usr/bin/env python3
"""DM_ARM 日志查看器

用法:
    python3 user_py/record.py <csv>              # 弹窗显示
    python3 user_py/record.py <csv> out.png      # 直接存图（无显示器时用）

列（Record_Node 以 200Hz 写出）:
    t                 录制起点起的秒数
    pos1..6           关节角 mang_inf（跨圈累计，已减零点）
    vel1..6           速度 sp
    tq1..6            反馈力矩 Torque
    cmd1..6           指令力矩 g_arm_torque
    err1..6           ERR（0 未使能 / 1 正常 / 8,9,A,B,C,D,E 故障）
    trot1..6 tmos1..6 线圈 / MOS 温度
    skip              发送线程累计"放弃追赶"次数
"""

import sys
import warnings

import numpy as np
import matplotlib.pyplot as plt

JOINTS = range(1, 7)


def load(path):
    """读 CSV；程序被强杀时最后一行可能是半截，这里自动丢弃。"""
    with warnings.catch_warnings():     # genfromtxt 对坏行会刷 ConversionWarning
        warnings.simplefilter("ignore")
        d = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True,
                                        invalid_raise=False,
                                        filling_values=np.nan))
    if d.dtype.names is None:
        sys.exit(f"读不到列名，检查文件格式: {path}")
    if d.size == 0:
        sys.exit(f"文件里没有数据行: {path}")

    bad = ~np.isfinite(d["t"])
    if bad.any():
        print(f"警告: 丢弃 {int(bad.sum())} 行不完整数据（程序退出时被打断）")
        d = d[~bad]
    return d


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)

    path = sys.argv[1]
    d = load(path)
    t = d["t"]
    names = d.dtype.names or ()
    has_skip = "skip" in names

    fig, ax = plt.subplots(6, 1, figsize=(14, 19), sharex=True)

    # ① 关节角
    for i in JOINTS:
        ax[0].plot(t, d[f"pos{i}"], lw=1.0, label=f"J{i}")
    ax[0].set_ylabel("pos [rad]")
    ax[0].legend(ncol=6, fontsize=8)
    ax[0].grid(True)

    # ② 速度
    for i in JOINTS:
        ax[1].plot(t, d[f"vel{i}"], lw=1.0, label=f"J{i}")
    ax[1].set_ylabel("vel [rad/s]")
    ax[1].legend(ncol=6, fontsize=8)
    ax[1].grid(True)

    # ③ 力矩：指令(实线) vs 反馈(虚线)
    for i in JOINTS:
        ax[2].plot(t, d[f"cmd{i}"], lw=1.0, label=f"cmd{i}")
        ax[2].plot(t, d[f"tq{i}"], "--", lw=0.9, alpha=0.6, label=f"fb{i}")
    ax[2].set_ylabel("torque [Nm]")
    ax[2].legend(ncol=6, fontsize=7)
    ax[2].grid(True)

    # ④ ERR
    for i in JOINTS:
        ax[3].step(t, d[f"err{i}"], where="post", lw=1.0, label=f"err{i}")
    ax[3].set_ylabel("ERR")
    ax[3].legend(ncol=6, fontsize=8)
    ax[3].grid(True)

    # ⑤ 温度
    for i in JOINTS:
        ax[4].plot(t, d[f"trot{i}"], lw=1.0, label=f"rotor{i}")
        ax[4].plot(t, d[f"tmos{i}"], "--", lw=0.9, alpha=0.6, label=f"mos{i}")
    ax[4].set_ylabel("temp [C]")
    ax[4].legend(ncol=6, fontsize=7)
    ax[4].grid(True)

    # ⑥ 发送节拍
    if has_skip:
        skip = d["skip"]
        ax[5].step(t, skip, where="post", lw=1.2, label="skip total")
        if skip.size > 1:
            ax[5].plot(t[1:], np.diff(skip), ".", ms=4, alpha=0.8,
                       label="skip / sample")
        ax[5].legend(fontsize=8)
    else:
        ax[5].text(0.5, 0.5, "no 'skip' column", ha="center", va="center",
                   transform=ax[5].transAxes)
    ax[5].set_ylabel("skip")
    ax[5].set_xlabel("t [s]")
    ax[5].grid(True)

    # 每次跳过画一条竖线，方便和角度/力矩毛刺对照
    if has_skip:
        idx = np.nonzero(np.diff(d["skip"]) > 0)[0] + 1
        if 0 < idx.size <= 200:
            for k in idx:
                ax[0].axvline(t[k], color="r", ls=":", lw=0.8, alpha=0.6)

    # 控制台摘要
    dur = float(t[-1] - t[0]) if t.size > 1 else 0.0
    print(f"时长 {dur:.2f} s，{t.size} 个采样点"
          f"（≈ {t.size / max(dur, 1e-9):.0f} Hz）")
    if has_skip:
        print(f"累计 skip = {int(d['skip'][-1])}")
    err_max = max(int(np.nanmax(d[f"err{i}"])) for i in JOINTS)
    t_max = max(float(np.nanmax(d[f"trot{i}"])) for i in JOINTS)
    print(f"最大 ERR = {err_max}，最高线圈温度 = {t_max:.1f} C")

    fig.suptitle(path, fontsize=9)
    fig.tight_layout()

    if len(sys.argv) >= 3:
        out = sys.argv[2]
        fig.savefig(out, dpi=150, bbox_inches="tight")
        print("saved:", out)
    else:
        plt.show()


if __name__ == "__main__":
    main()