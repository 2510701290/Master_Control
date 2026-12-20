#!/usr/bin/env python3
"""深入分析：模拟速度低通+门控，分解静止时 cmd 抖动来源（重力项 vs 动态项）。"""
import sys
import warnings
import numpy as np

path = sys.argv[1] if len(sys.argv) > 1 else \
    '/home/rm/Desktop/Master_Control/log/dm_arm_20261213_191012.csv'

with warnings.catch_warnings():
    warnings.simplefilter('ignore')
    d = np.genfromtxt(path, delimiter=',', names=True, invalid_raise=False)
t = d['t']
d = d[np.isfinite(t)]
t = d['t']

# 模拟速度低通（α=0.2）——用 200Hz 数据近似
alpha = 0.2
def lowpass(x):
    y = np.empty_like(x)
    y[0] = x[0]
    for i in range(1, len(x)):
        y[i] = alpha * x[i] + (1 - alpha) * y[i-1]
    return y

for j in (2, 3):
    vel = d[f'vel{j}']
    pos = d[f'pos{j}']
    cmd = d[f'cmd{j}']
    vf = lowpass(vel)

    # 门控状态模拟（enter=0.03, exit=0.08）
    gate = np.zeros(len(vf), dtype=bool)   # True = 静止
    st = True
    for i in range(len(vf)):
        mx = np.abs(vf[i])
        if st:
            if mx > 0.08: st = False
        else:
            if mx < 0.03: st = True
        gate[i] = st

    still = np.abs(vel) < 0.05
    print(f'--- J{j} ---')
    print(f'  静止时段({(still.mean()*100):.1f}%) 中，门控判"静止"的比例: {(gate[still].mean()*100):.1f}%')
    print(f'  静止时 vel_filt 范围: [{vf[still].min():.4f}, {vf[still].max():.4f}]')

    # 真正持续静止：连续 N 拍 |vel|<0.05
    N = 25  # 125ms
    cont = np.zeros(len(still), dtype=bool)
    cnt = 0
    for i in range(len(still)):
        cnt = cnt + 1 if still[i] else 0
        cont[i] = cnt >= N

    dc = np.diff(cmd)
    dp = np.diff(pos)
    s = cont[1:] & still[1:]
    if s.sum() > 20:
        corr_pos = np.corrcoef(dc[s], dp[s])[0, 1]
        print(f'  持续静止({N*5}ms) 中 cmd_diff 与 pos_diff 相关: {corr_pos:.3f}')
        # 重力项梯度：线性拟合 cmd ~ pos（持续静止时段）
        idx = np.nonzero(s)[0]
        A = np.vstack([pos[idx], np.ones(len(idx))]).T
        k, b = np.linalg.lstsq(A, cmd[idx+1], rcond=None)[0]
        print(f'  持续静止 cmd 对 pos 斜率(重力项梯度): {k:.2f} N·m/rad')
        print(f'  pos_diff std: {np.std(dp[s]):.5f} rad, 重力项抖动估算: {abs(k)*np.std(dp[s]):.4f} N·m')
        print(f'  持续静止 cmd_diff std: {np.std(dc[s]):.4f} N·m')
