// SPDX-License-Identifier: GPL-3.0
// MOTOR_DM 总线路径集成测试：用 .test/fake_can.so 垫片模拟 AF_CAN，
// 验证「回调注册 -> RX 线程 -> 按 ID 分发 -> DM_update(frame) 解包」整条链路。
//
// 运行：
//   g++ -std=c++17 -O2 -I src -I src/protocol -I src/DM_Motor .test/dm_motor_bus_test.cpp \
//       build/src/DM_Motor/libdm_motor.a build/src/protocol/libmotors_can.a \
//       build/src/protocol/libmotors_canfd.a \
//       -lspdlog -lfmt -lboost_system -lpthread -o .test/dm_motor_bus_test
//   LD_PRELOAD=$PWD/.test/fake_can.so ./.test/dm_motor_bus_test

#include "DM_Motor.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <vector>

int main()
{
    // BUSY_POLL + DIRECT：垫片不实现 select 的可读性判断，只有忙轮询能收到帧；
    // rx_priority=0 不切 SCHED_FIFO（避免本机 RLIMIT_RTTIME=200ms 把进程杀掉）。
    CanScheduleConfig cfg;
    cfg.wait_mode = CanWaitMode::BUSY_POLL;
    cfg.tx_mode = CanTxMode::DIRECT;
    cfg.rx_cpu = -1;
    cfg.tx_cpu = -1;
    cfg.rx_priority = 0;
    cfg.tx_priority = 0;
    cfg.rt_budget_us = 5000;

    auto bus = MotorsSocketCAN::get("can0", cfg);
    if (!bus || bus->get_fd() < 0) {
        std::printf("打开假总线失败\n");
        return 1;
    }

    MOTOR_DM m(0x11, 0x01, bus.get());   // 反馈 0x11，发送 0x01
    std::vector<MOTOR_DM*> list{&m};
    MOTOR_DM::attach(bus.get(), list.data(), static_cast<int>(list.size()));

    // 手工造一帧反馈：
    // ERR=1(已使能) / id=1 / pos=0x8000 / vel=2048 / tq=2048 / 40℃ / 35℃
    can_frame fb{};
    fb.can_id = 0x11;
    fb.len = 8;
    fb.data[0] = 0x11;
    fb.data[1] = 0x80;
    fb.data[2] = 0x00;
    fb.data[3] = 0x80;
    fb.data[4] = 0x08;
    fb.data[5] = 0x00;
    fb.data[6] = 40;
    fb.data[7] = 35;

    // 先丢一帧别的 ID 进去：它不能被当成 0x11 的反馈
    can_frame decoy{};
    decoy.can_id = 0x12;
    decoy.len = 8;
    decoy.data[0] = 0x1E;   // ERR=E
    bus->transmit(decoy);

    // 垫片把 write 原样回环，所以这帧会被 RX 线程读回来并进回调
    for (int i = 0; i < 20 && m.ERR != 1; ++i) {
        can_frame dup = fb;
        bus->transmit(dup);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    int fail = 0;
    if (m.DM_update() != DM_OK) {
        std::printf("✗ DM_update 没有拿到反馈\n");
        ++fail;
    }
    if (m.ERR != 1) {
        std::printf("✗ ERR=%d，应为 1（回调没把反馈送到电机，或 decoy 被误收）\n", m.ERR);
        ++fail;
    }
    if (m.id != 1) {
        std::printf("✗ id=%d，应为 1\n", m.id);
        ++fail;
    }
    if (m.T_Rotor != 40.0f || m.T_MOS != 35.0f) {
        std::printf("✗ 温度 %0.f/%0.f，应为 40/35\n", m.T_Rotor, m.T_MOS);
        ++fail;
    }
    // 2048 只是 12 位量程的近似中点，±45 量程下 sp 约 0.011，容差放到 0.02
    if (std::fabs(m.mang) > 0.02f || std::fabs(m.sp) > 0.02f || std::fabs(m.Torque) > 0.02f) {
        std::printf("✗ 解包数值不对：mang=%+.4f sp=%+.4f tq=%+.4f\n", m.mang, m.sp, m.Torque);
        ++fail;
    }
    std::printf("反馈：id=%d ERR=%d mang=%+.4f sp=%+.4f tq=%+.4f T=%.0f/%.0f\n", m.id, m.ERR,
                m.mang, m.sp, m.Torque, m.T_Rotor, m.T_MOS);

    // 直接喂一帧给 DM_update(frame)：这是给自定义回调用的重载
    can_frame direct = fb;
    direct.data[6] = 41;
    direct.data[7] = 36;
    if (m.DM_update(direct) != DM_OK || m.T_Rotor != 41.0f || m.T_MOS != 36.0f) {
        std::printf("✗ DM_update(frame) 没解包成功\n");
        ++fail;
    }
    // ID 不对 / len 太短都必须报错
    can_frame wrong = fb;
    wrong.can_id = 0x12;
    if (m.DM_update(wrong) != DM_ERROR) {
        std::printf("✗ DM_update(frame) 应拒绝错误 ID\n");
        ++fail;
    }
    can_frame shortf{};
    shortf.can_id = 0x11;
    shortf.len = 4;
    if (m.DM_update(shortf) != DM_ERROR) {
        std::printf("✗ DM_update(frame) 应拒绝短帧\n");
        ++fail;
    }

    // 无参 DM_update() 只重复解包，不喂狗
    m.watch_dog_cnt = 5;
    if (m.DM_update() != DM_OK || m.watch_dog_cnt != 5) {
        std::printf("✗ 无参 DM_update() 不应喂狗\n");
        ++fail;
    }

    // 看门狗：超时置 0x0D；收到有效帧后 DM_update(frame) 自动喂狗并恢复 ERR
    m.watch_dog_timeout = 1;
    m.watch_dog();
    if (m.ERR != 0x0D) {
        std::printf("✗ watch_dog 超时后 ERR=0x%X，应为 0x0D\n", m.ERR);
        ++fail;
    }
    // 超时后重复解包旧帧，也不能把 0x0D 清掉
    if (m.DM_update() != DM_OK || m.ERR != 0x0D) {
        std::printf("✗ 看门狗超时后被旧帧解包清掉了\n");
        ++fail;
    }
    if (m.DM_update(fb) != DM_OK || m.watch_dog_cnt != 0) {
        std::printf("✗ DM_update(frame) 没有喂狗\n");
        ++fail;
    }

    // 已使能 -> MIT 应该真的发出去（DIRECT 模式下能拿到写结果）
    const DM_Status st = m.DM_MIT(0.0f, 0.0f, 0.5f, 0.1f, 0.0f);
    if (st != DM_OK) {
        std::printf("✗ DM_MIT 发送失败（err_cnt=%u）\n", m.motor_send_error_cnt);
        ++fail;
    }
    std::printf("DM_MIT -> %s（err_cnt=%u）\n", st == DM_OK ? "ok" : "fail",
                m.motor_send_error_cnt);

    // 未使能的电机不能再发 MIT（ERR != 1 时库直接返回 DM_ERROR）
    MOTOR_DM idle(0x15, 0x05, bus.get());
    if (idle.DM_MIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f) != DM_ERROR) {
        std::printf("✗ 未使能电机 DM_MIT 应返回 DM_ERROR\n");
        ++fail;
    }

    if (fail == 0) {
        std::printf("\n链路测试通过 ✅\n");
        return 0;
    }
    std::printf("\n失败 %d 项 ❌\n", fail);
    return 1;
}
