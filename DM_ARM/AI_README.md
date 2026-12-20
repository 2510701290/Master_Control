# DM_ARM 工程交接说明（给下一个 AI / 开发者）

## 一句话定位
ROS2 + 达妙(DM)电机的**六轴机械臂力矩控制器**。核心是重力补偿 `GravityComp` + 动态力补偿 `DynamicsComp`（递归牛顿-欧拉 RNEA），经 CAN FD(can0) 以 MIT 模式直接下发力矩，实现"零重力/低惯量"拖拽。

## 物理系统
- 6 台达妙电机，CAN ID 0x01..0x06，can0 = 1Mbps（FD 数据 5Mbps），can1 = 1M 回环（不进主控）。
- 关节映射（**电机数组下标 = g_arm 下标 = g_arm_torque 下标 = CSV 列号，一一对应**）：

| 下标 | 关节 | CAN ID | 备注 |
|------|------|--------|------|
| 0 | J1 底座 yaw | 0x01 | 轴竖直，重力≈0 |
| 1 | J2 肩 pitch | 0x02 | main.cpp 取负 |
| 2 | J3 肘 | 0x03 | 1.5:1 传动（角÷1.5） |
| 3 | J4 腕 | 0x04 | main.cpp 取负 |
| 4 | J5 | 0x05 | scale 表取负 |
| 5 | J6 | 0x06 | 无取负 |

- 模型侧是 **7 关节**：中间插一个四连杆从动 `Joint_3_1`（mimic，`q_3_1 = −q_2`，无电机），
  由 `kMimicJoint=1 / kMimicIndex=3 / kMimicMult=-1` 描述，重力/动态都把它投影回 J2（`τ_2 += −τ_3_1`）。
- 依赖：`can/` 源码在同级目录（CMake 自动 `../can`，或 `CAN_ROOT=...`）；URDF 在 `../A_Model/robot_with_inertial.urdf`。

## 构建 / 运行
```bash
./build.sh            # 增量编译（自动 source ROS，优先 ninja）
./run.sh              # source ROS + 必要时 sudo 启动
./run.sh --check      # 只看 ROS / can0 / can1 / 权限
./build.sh --clean    # 删 build/ 重编
```
- VS Code 有现成 task：`build` / `run` / `check env`。
- 新增 `.cpp` 放 `src/` 即可，CMake 用 `file(GLOB ... CONFIGURE_DEPENDS)` 自动收集，不用改 CMakeLists。
- 机器：Ubuntu 22.04 / kernel 6.8 非 RT / ROS2 humble / i7-13620H（P 核 4.9GHz，E 核）。

## 代码结构
```
inc/  ArmParams.hpp         # 自动生成，勿手改（gen_arm_params.py 生成）
      GravityComp.hpp/.cpp  # 重力补偿：雅可比几何法 τ=(a×g)·(S−M·p)
      DynamicsComp.hpp/.cpp # 动态补偿：RNEA，纯动态项 M q̈ + C q̇（不含重力）
      ArmState.hpp          # JOINT_NUM/DmArray/ArmState(g_arm)/Arm_Torque(g_arm_torque)
      DM_Send_TimerNode.hpp       # 发送节点声明
      DM_Start_TimerNode.hpp      # 上电初始化节点声明
      DM_Watch_Dog_TimerNode.hpp  # 看门狗节点声明
      DM_Arm_Cal_Node.hpp         # 1kHz 补偿计算节点声明
      Key.hpp               # 键盘使能（Cal_En/G_En 开关）
      Rtutil.hpp            # PeriodicLoop / RT 线程封装
src/  main.cpp              # CAN 配置、6 台电机、can0_rx_callback（写 g_arm）
      DM_Arm_Cal.cpp        # 1kHz worker：重力+动态 → g_arm_torque
      DM_Send_TimerNode.cpp # 6kHz 轮转发 MIT 帧（每台 1kHz）
      DM_Start_TimerNode.cpp# 200ms 逐台清错使能
      DM_Watch_Dog_TimerNode.cpp # 200ms 喂狗 + Cal_En 边沿
      A_Record.cpp          # 200Hz 写 CSV 日志
      Key.cpp
tools/                      # 离线工具（见 tools/README.md）
user_py/record.py           # CSV 绘图查看器
```

## 数据流
```
can0 RX(独立核 cpu6) → dm->DM_update → main.cpp 回调:
    g_arm.set(i, 关节角, 关节速)   ← 这里完成 减零点/取负/除传动比
              ↓
DM_Arm_Cal worker(1kHz, CFS):
    snapshot(pos,vel) → GravityComp(重力 tau_g) + DynamicsComp(动态 tau_d, 内部滤波+差分+RNEA)
    tau = tau_g + tau_d (tau_d 限幅 ±5)
    if Cal_En && G_En && Cal_ID_En[i]: g_arm_torque.set(i, tau[i])  else 0
              ↓
DM_Send worker(6kHz, cpu4, 每台 1kHz): DM_FD_MIT(0,0,0,0, g_arm_torque.get(i))
```

## 符号 / 零位 / 传动比约定（最易错，勿再改）
`gen_arm_params.py` 生成到 `ArmParams.hpp` 的三张表（当前值）：

```
kMotorJoint  = {0, 1, 2, 4, 5, 6}     # 电机 m → 模型关节
kAngleScale  = {1, 1, 1, 1, -1, 1}    # 只做符号
kAngleOffset = {0, -2.79253, 1.32645, 0, 0, 0}   # 台大零位→CAD 零位
kTorqueScale = {1, -1, 1.5, -1, -1, 1}           # 传动比 / 轴反向
```
规则（已验证，别乱动）：
- **J2**：main.cpp 取负（角/速都取负）+ `kAngleScale=1` + `kTorqueScale=-1`。
- **J3**：main.cpp 不取负、角÷1.5 + `kTorqueScale=1.5` + `kAngleOffset=+1.32645`(+76°)。
- **J4**：main.cpp 取负 + `kTorqueScale=-1`。
- **J5**：scale 表取负（`kAngleScale=-1` + `kTorqueScale=-1`）。
- **J6**：全 1。
- 角度和力矩取负必须**成对**出现（虚功原理），否则符号错乱。
- `fk_reset_angle = {0.0, 1.5651, -0.4566, 0.0, 0.0449175835}`（main.cpp 回调里）。

## 补偿算法现状（2026-12 调试中）
`DM_Arm_Cal.cpp` 顶部常量：
- `kGravityGain = 1.0` —— 重力补偿，真机已验证（臂能浮住）。
- `kInertiaGain = 0.0` —— 惯性项 M q̈ **已关**（差分滞后会变负阻尼→自激）。
- `kCoriolisGain = 0.2` —— 科氏项，全补(1.0)猛推时会飙到 12 N·m 饱和反直觉，降到 0.2。
- `kDynTorqueClamp = 5.0` —— 动态力矩限幅。
- 滤波：`vel_filter=0.4, qdd_filter=0.3, qdd_deadband=5, qdd_clamp=150, vel_gate=(0.03, 0.05)`。
- 已使能：`Cal_ID_En[0..4]`（J1–J5）；J6 未使能。

### 关键教训（踩过的坑，务必看）
1. **CSV 的 pos 是 mang_inf（原始电机角）**，不是关节侧角度。喂模型前要还原 main.cpp 回调换算（见 tools/README.md）。
2. **RNEA forward 里关节原点线加速度 v̇_j 必须用父连杆的 ω/ω̇**（r_vec 固定在父连杆上），用错动态项误差 8 N·m。
3. **不要手算 7 关节运动学**——正运动学符号极易错，一切以 `gravity_pose` / `dynamics_pose` 实际输出为准。
4. **惯性项全增益不可行**：从 12 位量化的速度差分估计加速度，滤波滞后会把前馈变成负阻尼，臂会自激（极限环）。无阻尼方案下只能压低/关掉惯性增益，或减小滞后。
5. **科氏项全补反直觉**：猛推时 C q̇ 随速度平方暴涨，100% 抵消后手臂走向不符合人手预期，且饱和在 ±5 限幅。
6. `test_gravity.py` 已修复（2026-12-19）：脚本会把 `MASS_SCALE`（J2 ×1.6347）写回 Pinocchio，对拍误差 ~1e-6 N·m。
7. `DM_Watch_Dog` 异常分支里 `g_arm_torque.zero()` 会突然卸力（TODO：改成斜坡衰减，当前未处理）。

## 验证方法
- 重力标定：`tools/gravity_pose.cpp`（单点算重力，标定第一手依据）+ 真机摆姿态比对保持力矩。
- 动态验证：`tools/test_dynamics.py`（Pinocchio rnea−gravity 对拍，~1e-6 N·m）。
- 日志：`A_Record.cpp` 200Hz 写 `/home/rm/Desktop/Master_Control/log/dm_arm_*.csv`，`user_py/record.py` 看。
- 关节标定历史：J2 质量 `MASS_SCALE=1.6347`（补 URDF 漏掉的电机/减速器质量，实测 +5.0 vs 模型 +3.79）。

## 环境杂项
- 发送线程绑 cpu4(core 8)，can0 RX 绑 cpu6(core 12)，均 4.9GHz P 核；arm_cal/start/wdog 不绑核走 CFS。
- 免 sudo：`./run.sh --setcap`（重编后要重做）。
- 沙箱 shell 看不到工作区外目录（`../can`、`A_Model/` 会显示不存在），要用 VS Code task 或非沙箱执行。
