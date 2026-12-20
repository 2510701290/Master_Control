#!/usr/bin/env python3
"""看持续静止时段 cmd 的原始序列和抖动模式。"""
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

alpha = 0.2
def lowpass(x):
    y = np.empty_like(x); y[0] = x[0]
    for i in range(1, len(x)):
        y[i] = alpha * x[i] + (1 - alpha) * y[i-1]
    return y

for j in (2, 3):
    vel = d[f'vel{j}']
    cmd = d[f'cmd{j}']
    pos = d[f'pos{j}']
    tq  = d[f'tq{j}']
    vf = lowpass(vel)

    # 门控
    gate = np.zeros(len(vf), dtype=bool)
    st = True
    for i in range(len(vf)):
        mx = abs(vf[i])
        if st:
            if mx > 0.08: st = False
        else:
            if mx < 0.03: st = True
        gate[i] = st

    still = np.abs(vel) < 0.05
    # 持续静止 25 拍
    N = 25
    cont = np.zeros(len(still), dtype=bool)
    cnt = 0
    for i in range(len(still)):
        cnt = cnt + 1 if still[i] else 0
        cont[i] = cnt >= N

    print(f'--- J{j} ---')
    idx = np.nonzero(cont)[0]
    print(f'  持续静止样本: {idx.size}')
    if idx.size > 30:
        seg = cmd[idx[:40]]
        print(f'  cmd 前40个值: {np.round(seg,3)}')
        print(f'  cmd 相邻差前20: {np.round(np.diff(seg)[:20],3)}')
        print(f'  tq(反馈力矩) 前40值: {np.round(tq[idx[:40]],3)}')

    # 门控静止 vs 运动 的 cmd diff
    dc = np.diff(cmd)
    g = gate[1:]
    if g.sum() > 10 and (~g).sum() > 10:
        print(f'  门控静止时 cmd diff_std: {np.std(dc[g]):.4f}')
        print(f'  门控运动时 cmd diff_std: {np.std(dc[~g]):.4f}')
        print(f'  门控运动占比: {(~g).mean()*100:.2f}%')

    # 持续静止且门控静止时，cmd 的 diff
    c2 = cont[1:] & gate[1:]
    if c2.sum() > 10:
        print(f'  持续静止&门控静止 cmd diff_std: {np.std(dc[c2]):.4f}')
