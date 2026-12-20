# can

CAN / CAN-FD 传输层 + 达妙 DM 电机驱动库 + 大疆 RoboMaster RM 电机驱动库。

## 编译

```bash
cd ~/Master_Control/can

cmake -S . -B build \
  -DCMAKE_DISABLE_FIND_PACKAGE_ament_cmake=ON

cmake --build build -j
```

`CMAKE_DISABLE_FIND_PACKAGE_ament_cmake=ON` 用于避开本机损坏的 ROS 2 ament；
机器上 ament 正常时可以去掉。

只编库，不编 demo：

```bash
cmake --build build --target motors_can motors_canfd dm_motor rm_motor -j
```

修改源码后直接重新执行 `cmake --build build -j` 即可增量编译。

依赖：`spdlog`、`fmt`、`boost`、`pthread`。

## 库的位置

```text
build/src/protocol/libmotors_can.a       经典 CAN
build/src/protocol/libmotors_canfd.a     CAN-FD
build/src/DM_Motor/libdm_motor.a         DM 电机驱动
build/src/RM_Motor/librm_motor.a         大疆 RM 电机驱动（经典 CAN）
```

头文件在：

```text
src/protocol/can.hpp
src/protocol/can_iso.hpp
src/protocol/canfd_iso.hpp
src/DM_Motor/DM_Motor.hpp
src/RM_Motor/RM_Motor.hpp
```

编译自己的程序时加 `-I ~/Master_Control/can/src`，然后：

```cpp
#include "protocol/can.hpp"
#include "DM_Motor.hpp"
#include "RM_Motor.hpp"
```

## 新建 1 Mbps 经典 CAN（给 RM 电机用）

硬件上需要独立的一路经典 CAN（例如 USB-CAN 暴露的 `can2`，不要和 DM 的 CAN-FD
`can0` 混用）。接口出现后执行：

```bash
# 方式一：脚本（默认 can2 / 1000000 / sample-point 0.8）
sudo ./tools/setup_can_1m.sh can2

# 方式二：ip 命令
sudo ip link set can2 down
sudo ip link set can2 type can bitrate 1000000 sample-point 0.8
sudo ip link set can2 up
```

程序里也可以直接配置（需要 CAP_NET_ADMIN / root）：

```cpp
CanBusConfig rm_cfg;
rm_cfg.bitrate      = 1000000;
rm_cfg.sample_point = 0.8;
rm_cfg.loopback     = false;

std::string err;
if (!MotorsSocketCAN::configure("can2", rm_cfg, &err))
    std::fprintf(stderr, "%s", err.c_str());
```

> 注：`can0` 在 DM_ARM 里是 FD 1M/5M；RM 电机只支持经典 CAN，需要单独一路 1M。

## RM_Motor 用法

支持型号（标准大疆协议，经典 CAN 1 Mbps）：

| 型号 | 电调 | 控制方式 | 控制帧 ID | 满量程 |
|---|---|---|---|---|
| `RM_M3508` | C620 | 电流 | ID 1~4: `0x200`；ID 5~8: `0x1FF` | `-16384~16384` ↔ ±20 A |
| `RM_M2006` | C610 | 电流 | ID 1~4: `0x200`；ID 5~8: `0x1FF` | `-10000~10000` ↔ ±10 A |
| `RM_GM6020` | 内置 | 电压 | ID 1~4: `0x1FF`；ID 5~7: `0x2FF` | `-25000~25000` ↔ ±24 V |

反馈 CAN ID：M3508/M2006 = `0x200 + ID`；GM6020 = `0x204 + ID`。
反馈帧 8 字节大端：`[0:1] 编码器(0~8191) [2:3] 转速 rpm [4:5] 电流原始值 [6] 温度`。

```cpp
#include "protocol/can.hpp"
#include "RM_Motor.hpp"

// 1) 取总线（假设已 configure 或 ip link 配好 1M）
CanScheduleConfig sch;
sch.wait_mode = CanWaitMode::SELECT;
sch.tx_mode   = CanTxMode::DIRECT;
auto bus = MotorsSocketCAN::get("can2", sch);

// 2) 建电机对象：ID 1~4 共用一帧 0x200，ID 5~8 共用 0x1FF
MOTOR_RM m1(1, bus.get(), RM_M3508);
MOTOR_RM m2(2, bus.get(), RM_M3508);
MOTOR_RM m3(3, bus.get(), RM_M3508);
MOTOR_RM m4(4, bus.get(), RM_M2006);
MOTOR_RM gm1(1, bus.get(), RM_GM6020);

std::vector<MOTOR_RM *> motors = {&m1, &m2, &m3, &m4, &gm1};
MOTOR_RM::attach(bus.get(), motors);   // 接收回调统一解包几台电机

// 3) 1 kHz 控制周期里：
m1.RM_SetCurrent(5.0f);     // A，超出量程会自动限幅
m2.RM_SetCurrent(-3.0f);
m3.RM_SetCurrent(0.0f);
m4.RM_SetCurrent(2.0f);
gm1.RM_SetVoltage(1.5f);    // V
MOTOR_RM::RM_SendAll(bus.get(), motors);  // 自动按 TX_ID 分组，每组只发一帧

// 反馈字段：
// m1.angle / m1.speed_rpm / m1.speed_rad_s / m1.current_a / m1.torque / m1.temperature
// m1.online（看门狗状态）
```

注意：

- `RM_SetCurrent/RM_SetVoltage/RM_SetRaw` 只更新该电机缓存，不直接发帧；
  由 `RM_SendAll` 把同组四路一起打包发送。
- 同一组（如 ID 1~4）必须共用一帧，不能每台单独发，否则会把其它槽位写成 0。
- `RM_SendAll` 走 `tx_send_now()` 直接写 socket；发送失败会置 `motor_send_state`、
  `motor_send_error_cnt++`。
- 看门狗：周期调用 `watch_dog()`，回调收帧会自动 `run_dog()`；超时后 `online=false`。
  `watch_dog_timeout = 0` 关闭看门狗。

## RM_Motor 单元测试

```bash
cd ~/Master_Control/can
cmake --build build --target rm_motor motors_can -j
g++ -O2 -std=c++17 -I src -I src/RM_Motor -I src/protocol \
    .test/rm_motor_test.cpp \
    build/src/RM_Motor/librm_motor.a build/src/protocol/libmotors_can.a \
    -lspdlog -lfmt -lboost_system -lpthread -o /tmp/rm_motor_test
/tmp/rm_motor_test
```
