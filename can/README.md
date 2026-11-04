# can

CAN / CAN-FD 传输层 + 达妙 DM 电机驱动库。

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
cmake --build build --target motors_can motors_canfd dm_motor -j
```

修改源码后直接重新执行 `cmake --build build -j` 即可增量编译。

依赖：`spdlog`、`fmt`、`boost`、`pthread`。

## 库的位置

```text
build/src/protocol/libmotors_can.a       经典 CAN
build/src/protocol/libmotors_canfd.a     CAN-FD
build/src/DM_Motor/libdm_motor.a         DM 电机驱动
```

头文件在：

```text
src/protocol/can.hpp
src/protocol/can_iso.hpp
src/protocol/canfd_iso.hpp
src/DM_Motor/DM_Motor.hpp
```

编译自己的程序时加 `-I ~/Master_Control/can/src`，然后：

```cpp
#include "protocol/can.hpp"
#include "DM_Motor.hpp"
```
