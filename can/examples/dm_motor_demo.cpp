// SPDX-License-Identifier: GPL-3.0
/**
 * @file dm_motor_demo.cpp
 * @brief MOTOR_DM 用法示例：一条总线 + 若干电机，读反馈；加 --move 才发控制帧。
 *
 * 用法（每台电机只写一个 ID，demo 把这个 ID 同时当发送和反馈；
 *       要分开收发 ID，直接调 MOTOR_DM(rx_id, tx_id, bus)）：
 *   ./dm_motor_demo can1 1                    # 只听：发 0x01，收 0x01 的反馈
 *   ./dm_motor_demo can1 1 2 3                # 一条总线上挂 3 台
 *   ./dm_motor_demo can1 1 --fd               # 电机走 CAN FD
 *   ./dm_motor_demo can1 1 --move             # 使能 + 1 kHz 发阻尼控制帧（kp=0 kd=0.2）
 *
 * 注意：--move 只发送 kp=0 / kd=0.2 / tq=0 的阻尼帧，不给位置力，电机不会跑飞。
 *       第一次上真机请先用不带 --move 的方式确认 ID、方向、量程都对。
 */

#include "DM_Motor.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

namespace {
std::atomic<bool> g_stop{false};

void on_signal(int) { g_stop.store(true); }

void usage(const char* argv0)
{
    std::printf(
        "用法: %s <can接口> <ID> [<ID> ...] [--fd] [--move]\n"
        "  ID             电机 ID（demo 里同时当发送和反馈），0x 前缀按十六进制解析\n"
        "  --fd           走 CAN FD（MotorsSocketCANFD），否则走经典 CAN\n"
        "  --move         使能电机并 1 kHz 发阻尼帧（默认只读反馈，不发任何控制帧）\n",
        argv0);
}
}  // namespace

int main(int argc, char** argv)
{
    const char* iface = nullptr;
    bool use_fd = false;
    bool move = false;
    std::vector<uint16_t> ids;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--fd") == 0) {
            use_fd = true;
        } else if (std::strcmp(argv[i], "--move") == 0) {
            move = true;
        } else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            usage(argv[0]);
            return 0;
        } else if (!iface) {
            iface = argv[i];
        } else {
            // demo 的命令行每台电机只收一个 ID，写 "1:0x11" 这种就报错
            if (std::strchr(argv[i], ':') != nullptr) {
                std::fprintf(stderr,
                             "这个 demo 每台电机只收一个 ID（发送和反馈用同一个），不要写 发送ID:接收ID：%s\n",
                             argv[i]);
                return 2;
            }
            ids.push_back(static_cast<uint16_t>(std::strtoul(argv[i], nullptr, 0)));
        }
    }
    if (!iface || ids.empty()) {
        usage(argv[0]);
        return 2;
    }

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    // 1) 取总线。想改调度（BUSY_POLL / DIRECT / 绑核）就传 CanScheduleConfig，
    //    并注意必须在建电机**之前**配好（同一根总线只有一个 socket 实例）。
    std::shared_ptr<MotorsSocketCAN> bus;
    std::shared_ptr<MotorsSocketCANFD> bus_fd;
    if (use_fd) {
        bus_fd = MotorsSocketCANFD::get(iface);
    } else {
        bus = MotorsSocketCAN::get(iface);
    }
    if ((!bus && !bus_fd) || (bus && bus->get_fd() < 0) || (bus_fd && bus_fd->get_fd() < 0)) {
        std::fprintf(stderr, "打开 %s 失败（总线没 up 或设备没插）\n", iface);
        return 1;
    }

    // 2) 建电机对象。命令行只给一个 ID，这里同时当发送和反馈（达妙先发后收）。
    std::vector<std::unique_ptr<MOTOR_DM>> motors;
    std::vector<MOTOR_DM*> raw;
    for (uint16_t id : ids) {
        motors.emplace_back(use_fd ? new MOTOR_DM(id, id, bus_fd.get()) : new MOTOR_DM(id, id, bus.get()));
        raw.push_back(motors.back().get());
    }

    // 3) 一条总线只注册一个回调，内部按 RX_ID 分发并直接 DM_update(frame)，
    //    所以下面的主循环不用再调 DM_update()。同一条总线不要 attach 两次。
    if (use_fd) {
        MOTOR_DM::attach(bus_fd.get(), raw.data(), static_cast<int>(raw.size()));
    } else {
        MOTOR_DM::attach(bus.get(), raw.data(), static_cast<int>(raw.size()));
    }

    std::printf("总线 %s（%s），电机数 %zu，模式：%s\n", iface, use_fd ? "CAN FD" : "经典 CAN",
                motors.size(), move ? "使能 + 1 kHz 阻尼控制" : "只读反馈");

    // 4) 只读模式：每 500 ms 打印一次反馈
    if (!move) {
        unsigned long tick = 0;
        while (!g_stop.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            std::printf("[%5lu] ", ++tick);
            for (auto& m : motors) {
                m->update_PI_mang_inf_basic_zeromang();
                std::printf("id=%02X err=%X mang=%+.3f(inf %+.3f) sp=%+.3f tq=%+.3f "
                            "T=%2.0f/%2.0f | ",
                            m->RX_ID, m->ERR, m->mang, m->mang_inf, m->sp, m->Torque,
                            m->T_Rotor, m->T_MOS);
            }
            std::printf("\n");
            std::fflush(stdout);
        }
        std::printf("退出（发送失败次数：");
        for (auto& m : motors) std::printf("%u ", m->motor_send_error_cnt);
        std::printf("）\n");
        return 0;
    }

    // 5) 控制模式：先使能，等反馈确认 ERR == 1 再开始发帧
    for (auto& m : motors) m->DM_Start();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!g_stop.load() && std::chrono::steady_clock::now() < deadline) {
        bool all = true;
        for (auto& m : motors) {
            all = all && (m->ERR == 1);
        }
        if (all) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    bool ready = true;
    for (auto& m : motors) {
        if (m->ERR != 1) {
            std::fprintf(stderr, "电机 rx=0x%02X 没有回 ERR=1（当前 0x%X），中止。\n", m->RX_ID, m->ERR);
            ready = false;
        }
    }
    if (!ready) {
        for (auto& m : motors) {
            if (use_fd) {
                m->DM_FD_End();
            } else {
                m->DM_End();
            }
        }
        return 1;
    }

    // 6) 1 kHz 阻尼控制：kp=0 / kd=0.2 / tq=0，电机不会自己跑
    std::uint64_t sent = 0;
    auto next = std::chrono::steady_clock::now();
    while (!g_stop.load()) {
        for (auto& m : motors) {
            if (use_fd) {
                m->DM_FD_MIT(m->mang, 0.0f, 0.0f, 0.2f, 0.0f);
            } else {
                m->DM_MIT(m->mang, 0.0f, 0.0f, 0.2f, 0.0f);
            }
        }
        ++sent;

        next += std::chrono::milliseconds(1);
        const auto now = std::chrono::steady_clock::now();
        if (now > next + std::chrono::milliseconds(5)) next = now;  // 落后太多就重新对齐
        std::this_thread::sleep_until(next);

        if (sent % 1000 == 0) {
            std::printf("[%6llu] ", static_cast<unsigned long long>(sent));
            for (auto& m : motors) {
                std::printf("rx=%02X mang=%+.3f sp=%+.3f tq=%+.3f err=%X | ", m->RX_ID, m->mang, m->sp,
                            m->Torque, m->ERR);
            }
            std::printf("\n");
            std::fflush(stdout);
        }
    }

    // 7) 收尾：失能
    for (auto& m : motors) {
        if (use_fd) {
            m->DM_FD_End();
        } else {
            m->DM_End();
        }
    }
    std::printf("已退出，共发 %llu 帧\n", static_cast<unsigned long long>(sent));
    return 0;
}
