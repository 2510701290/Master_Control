# tools/ 工具说明

DM_ARM 的离线工具集：参数生成、真机标定、与 Pinocchio 对拍验证、CSV 日志分析。
**这些文件都不参与主程序编译**——CMake 只自动收集 `src/*.cpp`，tools/ 下的 `.cpp` 要手动 `g++` 编译到 `/tmp`。

## 编译约定（所有 C++ 工具通用）

```bash
g++ -O2 -std=c++17 $(pkg-config --cflags eigen3) -I inc <需要的 src 源文件> tools/xxx.cpp -o /tmp/xxx
```

每个工具头注释里都写了确切命令，照抄即可。

## ⚠️ 最重要的一条坑：CSV 里的 pos 是 mang_inf

`A_Record.cpp` 写进 CSV 的 **pos1..6 = 电机侧原始多圈角 `mang_inf`**（没减零点、没取负、没除传动比），vel = 原始 `sp`。
而 `GravityComp` / `DynamicsComp` 吃的是 **g_arm 里的"关节侧"角度**（`main.cpp` 的 `can0_rx_callback` 已经换算过）。

拿 CSV 去喂模型或对拍前，必须先还原回调里的换算（fk_reset_angle 见 `main.cpp`）：

| 关节 | 关节角 q（喂模型）      | 速度 v        |
|------|------------------------|---------------|
| J1   | mang1 − 0.0            | sp1           |
| J2   | −(mang2 − 1.5651)      | −sp2          |
| J3   | (mang3 + 0.4566) / 1.5 | sp3 / 1.5     |
| J4   | −(mang4 − 0.0)         | −sp4          |
| J5   | mang5 − 0.0449175835   | sp5           |
| J6   | mang6                  | sp6           |

`gravity_pose` / `dynamics_pose` 要的输入也是这个"关节侧"角度，**不是 mang_inf**。
（历史上曾拿 mang_inf 直接喂模型，得出"J2 重力符号反了、J3 差 2 倍"的错误结论，浪费大量时间。）

## 工具清单

### 参数生成
- **gen_arm_params.py** — 从 URDF 生成 `inc/ArmParams.hpp`（关节表 + 符号/零位/传动比 + 惯性张量）。
  ```bash
  python3 tools/gen_arm_params.py                # 默认 ../../A_Model/robot_with_inertial.urdf
  python3 tools/gen_arm_params.py path/to.urdf   # 指定 URDF
  ```
  里面 `MASS_SCALE`（Joint_2 ×1.6347）是真机标定修正，别删；改完要重跑生成再 `./build.sh`。

### 单点查询（标定第一手依据）
- **gravity_pose.cpp** — 给 6 个关节侧角度，打印每关节重力矩（含电机侧下发值）。
  ```bash
  g++ -O2 -std=c++17 $(pkg-config --cflags eigen3) -I inc src/GravityComp.cpp tools/gravity_pose.cpp -o /tmp/gravity_pose
  /tmp/gravity_pose q1 q2 q3 q4 q5 q6
  ```
- **dynamics_pose.cpp** — 给 6×(q, qd, qdd)，打印完整逆动力学（RNEA）电机侧力矩。
  ```bash
  g++ -O2 -std=c++17 $(pkg-config --cflags eigen3) -I inc src/DynamicsComp.cpp tools/dynamics_pose.cpp -o /tmp/dynamics_pose
  /tmp/dynamics_pose q1..q6 qd1..qd6 qdd1..qdd6
  ```

### 对拍验证（Pinocchio）
- **test_gravity.py** + **test_gravity.cpp** — GravityComp vs Pinocchio rnea 重力项。
  - `test_gravity.cpp`：stdin 对拍 + 静止自检，由 Python 驱动。
  - `python3 tools/test_gravity.py`：造 200 样本喂 C++，判误差 <1e-3 N·m。
  - 脚本会按 `gen_arm_params.py` 的 `MASS_SCALE`（J2 ×1.6347）把质量/惯量写回 Pinocchio，
    与实际 `ArmParams.hpp` 一致；对拍误差约 1e-6 N·m。
- **test_dynamics.py** + **test_dynamics.cpp** — DynamicsComp vs Pinocchio (rnea − gravity)。
  - `test_dynamics.cpp` 无参运行 = 静止自检（纯动态项静止应全 0）。
  - `python3 tools/test_dynamics.py`：300 样本对拍，参考 = pin.rnea − pin.computeGeneralizedGravity，误差 ~1e-6 N·m。
- **compare_cs.cpp** — 对比固件 `cs.c` 手调的重力补偿公式 vs GravityComp，单关节整圈扫描比幅值/零点平移/同号率。
  ```bash
  g++ -O2 -std=c++17 $(pkg-config --cflags eigen3) -I inc tools/compare_cs.cpp src/GravityComp.cpp -o /tmp/compare_cs
  /tmp/compare_cs
  ```

### CSV 日志分析
- **analyze_jitter.py** — 抖动来源总览：err=13 通讯丢失、cmd 相邻差、cmd 与 vel 相关性。
- **analyze_cmd.py** — 看静止时段 cmd 的原始序列和抖动模式（模拟速度低通 + 门控）。
- **analyze_gate.py** — 模拟速度低通+门控，把静止 cmd 抖动分解成重力项 vs 动态项。
  ```bash
  python3 tools/analyze_jitter.py /home/rm/Desktop/Master_Control/log/dm_arm_xxx.csv
  ```
  这些脚本内置了旧的门控参数（enter=0.03/exit=0.08），参数改了记得同步。

### 其它
- **_j4_sim_tmp.html** — 一次性的 J4 重力仿真脚本（浏览器里跑），完事可删。
- **user_py/record.py**（不在本目录）— 日志绘图查看器：
  ```bash
  python3 user_py/record.py <csv>              # 弹窗
  python3 user_py/record.py <csv> /tmp/a.png   # 无 GUI 存图
  ```

## CSV 列定义（A_Record.cpp 写出，200Hz）

`t, pos1..6, vel1..6, tq1..6, cmd1..6, err1..6, trot1..6, tmos1..6, skip`

| 列 | 含义 |
|----|------|
| pos | mang_inf（电机多圈角，**原始**，见上坑） |
| vel | sp（电机速度 rad/s） |
| tq  | dm->Torque（反馈力矩） |
| cmd | g_arm_torque（指令力矩，MIT 帧第 6 参） |
| err | 电机 ERR（0 未使能 / 1 正常 / 其它=故障码） |
| trot / tmos | 线圈 / MOS 温度 |
| skip | 发送线程累计"放弃追赶"次数 |

列 1..6 依次 = J1..J6 = 电机 CAN ID 0x01..0x06（底座→肩→肘→腕…）。
