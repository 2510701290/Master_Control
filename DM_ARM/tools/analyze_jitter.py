#!/usr/bin/env python3
"""分析 DM_ARM CSV 日志的抖动来源。"""
import sys
import warnings
import numpy as np

path = sys.argv[1] if len(sys.argv) > 1 else \
    '/home/rm/Desktop/Master_Control/log/dm_arm_20261213_184741.csv'

with warnings.catch_warnings():
    warnings.simplefilter('ignore')
    d = np.genfromtxt(path, delimiter=',', names=True, invalid_raise=False)
t = d['t']
d = d[np.isfinite(t)]
t = d['t']
print(f'时长 {t[-1]-t[0]:.2f}s, 采样 {t.size} (200Hz)\n')

# 1. err=13 通讯丢失
print('=== err=13（通讯丢失）===')
for i in range(1, 7):
    e = d[f'err{i}']
    idx = np.nonzero(e == 13)[0]
    if idx.size:
        print(f'  err{i}: {idx.size} 次 ({idx.size/t.size*100:.2f}%), '
              f'首 t={t[idx[0]]:.2f}s 末 t={t[idx[-1]]:.2f}s')
    else:
        print(f'  err{i}: 无')

# 2. cmd 抖动 vs err 状态
print('\n=== cmd 抖动(相邻差) vs err 状态 ===')
for i in range(2, 4):
    c = d[f'cmd{i}']
    e = d[f'err{i}']
    dc = np.diff(c)
    ok = e[1:] == 1
    lost = e[1:] == 13
    print(f'  cmd{i}: 正常 diff_std={np.std(dc[ok]):.4f}  '
          f'丢失 diff_std={np.std(dc[lost]) if lost.any() else 0:.4f}')

# 3. cmd 与 vel 的相关性
print('\n=== cmd_diff 与 vel_diff 相关性(正常时段) ===')
for i in range(2, 4):
    c = d[f'cmd{i}']
    v = d[f'vel{i}']
    e = d[f'err{i}']
    ok = e[1:] == 1
    dc = np.diff(c)[ok]
    dv = np.diff(v)[ok]
    corr = np.corrcoef(dc, dv)[0, 1]
    print(f'  J{i}: corr={corr:.3f}')

# 4. cmd 高频残差（去 25 点滑动平均）
print('\n=== cmd 高频残差 std（去 25 点滑动平均）===')
for i in range(2, 4):
    c = d[f'cmd{i}']
    ma = np.convolve(c, np.ones(25) / 25, mode='same')
    r = c - ma
    print(f'  cmd{i}: std={np.std(r):.4f} N·m')

# 5. 静止时段 cmd 抖动
print('\n=== vel≈0 静止时段 cmd 抖动 ===')
for i in range(2, 4):
    c = d[f'cmd{i}']
    v = d[f'vel{i}']
    e = d[f'err{i}']
    still = (np.abs(v) < 0.05) & (e == 1)
    if still.sum() > 10:
        dc = np.diff(c)[still[1:]]
        print(f'  J{i}: 静止占比 {still.mean()*100:.1f}%, cmd diff_std={np.std(dc):.4f} N·m')

# 6. vel 量化抖动（静止时 vel 的 LSB 跳变）
print('\n=== 静止时 vel 的量化跳变（vel≈0 附近）===')
for i in range(2, 4):
    v = d[f'vel{i}']
    e = d[f'err{i}']
    still = (np.abs(v) < 0.05) & (e == 1)
    if still.sum() > 10:
        vs = v[still]
        print(f'  J{i}: 静止 vel 唯一值={np.unique(np.round(vs,4)).size}, '
              f'范围 [{vs.min():.4f},{vs.max():.4f}]')

# 7. tq（反馈力矩）抖动
print('\n=== 反馈力矩 tq 抖动 ===')
for i in range(2, 4):
    q = d[f'tq{i}']
    dq = np.diff(q)
    print(f'  tq{i}: 均值 {np.mean(q):7.3f}  diff_std {np.std(dq):6.3f}')
