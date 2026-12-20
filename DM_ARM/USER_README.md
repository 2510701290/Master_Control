# record记录

## 弹窗看
python3 user_py/record.py /home/rm/Desktop/Master_Control/log/dm_arm_20261101_153012.csv

## 存图（SSH / 无 GUI）
python3 user_py/record.py <csv> /tmp/run1.png

## 一次看最新那份
python3 user_py/record.py "$(ls -t /home/rm/Desktop/Master_Control/log/*.csv | head -1)"


# DM_ARM 编译与运行

## 目录结构

```
DM_ARM/                        ← 整个文件夹可以整体 copy 到任意位置
├── inc/
│   ├── ArmState.hpp               # 公共定义 + ArmState/Arm_Torque 共享结构体
│   ├── DM_Send_TimerNode.hpp      # 发送节点声明
│   ├── DM_Start_TimerNode.hpp     # 上电初始化节点声明
│   ├── DM_Watch_Dog_TimerNode.hpp # 看门狗节点声明
│   └── DM_Arm_Cal_Node.hpp        # 补偿计算节点声明
├── src/
│   ├── main.cpp                   # 总线配置 / 6 台电机构造 / main()
│   ├── DM_Send_TimerNode.cpp      # 周期发送 MIT 帧
│   ├── DM_Start_TimerNode.cpp     # 200ms 清错 → 使能
│   └── DM_Watch_Dog_TimerNode.cpp # 200ms 喂狗
├── build.sh                       # 一键编译
├── run.sh                         # 一键运行（自动 source ROS + 提权）
├── CMakeLists.txt
└── build/                         # 生成物，可随时删
```

## 最快路径

```bash
cd DM_ARM        # 换成你的实际路径即可

./build.sh      # 编译（首次会自动把 can 的静态库也编好）
./run.sh        # 运行（自动 source ROS，需要 root 时自动 sudo）
```

## 换一个工作区 / 换一个文件夹

只要满足下面任意一条，`can` 依赖就能被自动找到，**不用改任何文件**：

| 情况 | 能否直接用 | 说明 |
|---|---|---|
| 新工作区里 `can/` 和 `DM_ARM/` 同级 | ✅ | 自动用 `../can` |
| `can/` 在上一层（`DM_ARM/../..`） | ✅ | 自动用 `../../can` |
| `can/` 在任意其它位置 | ✅ 设环境变量 | `CAN_ROOT=/path/to/can ./build.sh` |
| 用 cmake 手敲 | ✅ 传参数 | `cmake -S . -B build -DCAN_ROOT=/path/to/can` |

验证方法：

```bash
cp -a DM_ARM /tmp/new_ws/DM_ARM        # 或者用文件管理器直接拖
cd /tmp/new_ws/DM_ARM
./build.sh                             # 同级没 can 时：CAN_ROOT=... ./build.sh
```

新工作区里同样按约定放文件即可：`.hpp` 放 `inc/`，`.cpp` 放 `src/`——
**新增 `.cpp` 不用改 `CMakeLists.txt`**（见下面「新增 .cpp / .hpp」）。

依赖查找顺序（`CMakeLists.txt` 第三节）：`$CAN_ROOT` → `../can` → `../../can`。
配置完成时会打印实际用的路径：

```
--   项目根    : /tmp/new_ws/DM_ARM
--   CAN_ROOT  : /tmp/new_ws/can
```

## build.sh

| 命令 | 作用 |
|---|---|
| `./build.sh` | 增量编译，默认 Release，优先用 ninja + `nproc` 并行 |
| `./build.sh --clean` | 删掉 `build/` 从头编（改了 CMakeLists / 换编译器时用） |
| `./build.sh --debug` | Debug 版，带 `-g`，只在排查崩溃时用 |
| `./build.sh --can` | 先重编 `can` 依赖库，再编本项目（改了 can 源码时用） |
| `./build.sh -j 4` | 指定并行度 |
| `ROS_SETUP=/opt/ros/iron/setup.bash ./build.sh` | 换 ROS 发行版 |
| `CAN_ROOT=/path/to/can ./build.sh` | 指定 `can/` 所在目录 |

脚本做的三件事：`source /opt/ros/*/setup.bash` → `cmake -S . -B build` → `cmake --build build -j`。
之所以必须 source：`rclcpp` 是 ament 包，不 source 时 `find_package` 会报
`ModuleNotFoundError: No module named 'ament_package'`。

## run.sh

| 命令 | 作用 |
|---|---|
| `./run.sh` | source ROS → 检查 `can0`/`can1` → 需要时 `sudo -E` 启动 |
| `./run.sh --setcap` | 给 `build/main` 加 `cap_net_admin,cap_net_raw`，之后**不用 sudo** |
| `./run.sh --check` | 只检查环境（ROS / 网卡 / 权限），不启动 |

需要 root 的原因：`main()` 里 `MotorsSocketCAN::configure()` 会执行
`ip link set canX type can bitrate 1000000 ... up`，这属于 `CAP_NET_ADMIN`。
嫌每次 sudo 烦就 `./run.sh --setcap` 一次（重新编译后需要再做一次）。

## 手写命令（不用脚本时）

```bash
cd DM_ARM
source /opt/ros/humble/setup.bash

cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"

sudo -E ./build/main        # 或 ./run.sh
```

常用 cmake 参数：

```bash
cmake -S . -B build -DCAN_ROOT=/path/to/can        # can/ 不在 ../can
cmake -S . -B build -DDM_ARM_WARNINGS=OFF           # 关掉 -Wall -Wextra
cmake -S . -B build -DDM_ARM_USE_CCACHE=ON          # 重复编译用 ccache 加速
cmake -S . -B build -DDM_ARM_AUTO_BUILD_CAN=OFF     # 不自动编 can（CI 里更可控）
```

## 新增 .cpp / .hpp

**只需要放文件，然后 `./build.sh`。** 源文件是自动收集的：

```cmake
file(GLOB DM_ARM_SOURCES CONFIGURE_DEPENDS "${DM_ARM_ROOT}/src/*.cpp")
add_executable(main ${DM_ARM_SOURCES})
```

`CONFIGURE_DEPENDS` 让 CMake 每次构建前重新 glob，所以：

| 操作 | 要做什么 |
|---|---|
| 新增 `src/DM_Foo_TimerNode.cpp` | 直接 `./build.sh`（自动编进去） |
| 删除 `src/xxx.cpp` | 直接 `./build.sh`（自动不再编） |
| 在 `inc/` 里加/改 `.hpp` | 直接 `./build.sh`（头文件依赖 CMake 自己跟踪） |
| 改了 `can/` 的源码 | `./build.sh --can` |
| 改了 `CMakeLists.txt` | `./build.sh`（配置自动重跑；生成器冲突时 `--clean`） |

编译时会打印实际收集到的文件数，用来确认没漏：

```
-- 自动收集：src/ 4 个 .cpp，inc/ 1 个 .hpp
```

包含头文件不写 `inc/` 前缀、也不写 `../`，因为 `inc/` 已经在 `-I` 里：

```cpp
#include "DM_Send_TimerNode.hpp"    // 直接按文件名
```

## 常见问题

**`CMake Error: 找不到 .../can/src/protocol/can.hpp`**
工程找不到 `can/`。新工作区里放一个与 `DM_ARM/` 同级的 `can/`，或者
`CAN_ROOT=/path/to/can ./build.sh`。

**`ModuleNotFoundError: No module named 'ament_package'`**
没有 source ROS。用 `./build.sh`，或先 `source /opt/ros/humble/setup.bash`。

**`can0 不存在`**
USB-CAN 没插或驱动没加载：`sudo modprobe gs_usb`（视适配器而定），
然后 `sudo ip link set can0 up type can bitrate 1000000`。
`main()` 里 `configure()` 失败只会打印错误并继续，接着 `get()` 返回空指针 → 段错误，
所以**先确认接口在再跑**。

**`ninja: error: ... generator ...`、换生成器后报错**
`./build.sh --clean` 重新配置。

**改了 `can/` 但行为没变**
静态库是链接进去的，必须重编：`./build.sh --can`。

**想把 `build/` 也一起 copy？**
可以，但 `build/CMakeCache.txt` 里存着原来的绝对路径，换了位置最好 `rm -rf build`
（或 `./build.sh --clean`）重新配置。

**运行时要实时一点**
`sudo chrt -f 50 ./build/main`（配合 `isolcpus` 更彻底，但先确认 CAN 不是瓶颈）。
