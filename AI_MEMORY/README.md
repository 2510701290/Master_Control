# AI 记忆库 · 机械臂重力补偿项目

> 这个是写给**下一个我**看的。你没有对话记忆，先把这几页读完再动手。
> 更新规则：每次做出实质决定、发现新坑、改掉关键参数，都在对应文件里补一行，别覆盖历史。

---

## 一句话现状（2026-12-13）

六轴臂（DM 电机 + CAN-FD，ROS 2 Humble）已经**上过真机**：
重力补偿 `kGravityGain = 1.0` 能把臂浮住，`cmd − tq` 余差 < 0.05 N·m；
动态补偿（RNEA，`M q̈ + C q̇`）已接入并正在调参——惯性项因差分滞后会自激而暂关（0.0），
科氏项降到 0.2，J1–J5 已使能、J6 未使能。
下一步：压低静止时的 `cmd` 抖动（J2 约 0.15 N·m）、看门狗急停改斜坡、继续动态补偿调参。

---

## 三分钟了解这个项目

| 问题 | 答案 |
|---|---|
| 要做什么 | 六轴机械臂重力补偿 → 动态补偿 → 完整前馈控制 |
| 现在在哪一步 | 重力补偿实机通过；动态补偿调参中（J6 未使能） |
| 核心库 | Pinocchio 4.0.0（ROS 包），Python 用来算/验证，C++ 用来实时跑 |
| 算法 | 重力：一次正运动学 + 子树质量矩；动态：RNEA（M q̈ + C q̇），1 kHz |
| 参考模型 | 用户以前手调的 `DM_ARM/cs_control/cs.c` 简化模型（只对零位准） |
| 当前增益 | `kGravityGain=1.0` / `kInertiaGain=0.0` / `kCoriolisGain=0.2` / 动态限幅 ±5 N·m |

---

## 文件索引

| 文件 | 什么时候读 |
|---|---|
| `01_环境与路径.md` | 第一次进这个仓库、要跑任何脚本之前 |
| `02_机器人模型.md` | 要改 URDF、改质量、改零位、算关节顺序之前 |
| `03_重力补偿代码.md` | 要改重力/动态算法、改增益、接线、重新构建之前 |
| `04_cs参考模型.md` | 要对拍旧代码、判断"谁更准"之前 |
| `05_未决问题与风险.md` | **每次上真机之前必读** |
| `06_踩坑与教训.md` | 遇到莫名其妙的结果时，先来这里扫一眼 |

---

## 恢复工作的标准动作

```bash
cd /home/rm/Desktop/Master_Control          # 当前工作区（路径变了，见 01）
source /opt/ros/humble/setup.bash          # 不 source，python 里 import pinocchio 会失败

# 1) 看动态模型对不对（300 组 q/q̇/q̈ vs pin.rnea − gravity）
python3 DM_ARM/tools/test_dynamics.py       # 期望：最大误差 ~1e-06 N·m
#   重力也可用 gravity_pose 单点查；test_gravity.py 已过期（不知道 MASS_SCALE）

# 2) 看代码能不能编
cd DM_ARM && ./build.sh                     # 期望：结尾打印 build/main
./run.sh --check                            # 只看 ROS / can0 / can1 / 权限

# 3) 看某个位形的力矩
g++ -O2 -std=c++17 -I inc src/GravityComp.cpp tools/gravity_pose.cpp -o /tmp/gravity_pose
/tmp/gravity_pose 0 -2.7925 1.3265 0 0 0    # 电机侧角度
```

三条都过，说明环境没坏，可以动代码。

---

## 最重要的六条（如果只记六件事）

1. **`source /opt/ros/humble/setup.bash`** —— 否则 `import pinocchio` 直接 ModuleNotFoundError。
2. **Pinocchio 的 `Joint_3_1` 在 idx_q=6（最后）**，不是第 4 个。用错索引会静默算出错答案（我踩过）。
3. **台大零位 = URDF 的 `[0, −160°, +76°, 0, 0, 0]`** —— 这是所有角度换算的锚点。
4. **角度和力矩的取负必须成对**：J2/J4 的负号在 `main.cpp` 回调里，J5 的负号在 `kAngleScale/kTorqueScale` 表里。
   符号反了会把臂往下压；改接线/换电机后必须重新确认。
5. **CSV 里的 `pos` 是 `mang_inf`（原始电机角）**，不是关节角；喂模型前必须按 `main.cpp` 还原（减零点 / 取负 / 除 1.5）。
6. **惯性项 `kInertiaGain` 必须压低/关掉**（当前 0.0）——12 位速度差分 + 滤波滞后会变成负阻尼，臂会自激；科氏项也只给 0.2。

> 补充：`/tmp` 在部分沙箱 shell 里每次调用会消失，临时文件、编译、运行尽量放在**同一次** bash 调用里。

---

## 用户的语言习惯（避免误解）

- 说"关节角"时指 **URDF/DH 的关节角**，不是电机编码器角；电机角要先过 `fk_reset_angle` 和 J3 的 1.5 传动比才是关节角。
- 说"台大"指台湾大学那套 DH 建模零位，是他们实验室的标准。
- 说"重补"= 重力补偿；说"前馈"= 完整动力学前馈（含科氏力/惯性力）。

