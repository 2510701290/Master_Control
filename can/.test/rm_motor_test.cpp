// SPDX-License-Identifier: GPL-3.0
// MOTOR_RM 纯逻辑单元测试：不需要 CAN 硬件
//   ① 三种型号 CAN ID / 控制帧槽位
//   ② 反馈帧解包：编码器、转速、电流、温度
//   ③ 电流/电压控制量限幅与换算
//   ④ RM_PackFrame 大端打包
//   ⑤ 看门狗
// 编译方法见 README。

#include "RM_Motor.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

static int g_fail = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::printf("  ✗ %s:%d  %s\n", __FILE__, __LINE__, #cond);       \
            ++g_fail;                                                        \
        }                                                                    \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                       \
    do {                                                                            \
        const double _a = (a), _b = (b);                                            \
        if (std::fabs(_a - _b) > (tol)) {                                           \
            std::printf("  ✗ %s:%d  %s=%.6f  !=  %s=%.6f (tol %g)\n", __FILE__,     \
                        __LINE__, #a, _a, #b, _b, (double)(tol));                   \
            ++g_fail;                                                               \
        }                                                                           \
    } while (0)

static can_frame make_feedback(uint16_t id, uint16_t ecd, int16_t rpm,
                               int16_t current, uint8_t temp)
{
    can_frame f = {};
    f.can_id = id;
    f.len = 8;
    f.data[0] = static_cast<uint8_t>(ecd >> 8);
    f.data[1] = static_cast<uint8_t>(ecd & 0xFF);
    f.data[2] = static_cast<uint8_t>(static_cast<uint16_t>(rpm) >> 8);
    f.data[3] = static_cast<uint8_t>(static_cast<uint16_t>(rpm) & 0xFF);
    f.data[4] = static_cast<uint8_t>(static_cast<uint16_t>(current) >> 8);
    f.data[5] = static_cast<uint8_t>(static_cast<uint16_t>(current) & 0xFF);
    f.data[6] = temp;
    f.data[7] = 0;
    return f;
}

int main()
{
    // ── ① ID / 槽位 ──────────────────────────────────────────────
    std::printf("[1] CAN ID / slot\n");
    {
        MOTOR_RM m3508_1(1, nullptr, RM_M3508);
        CHECK(m3508_1.RX_ID == 0x201);
        CHECK(m3508_1.TX_ID == 0x200);
        CHECK(m3508_1.TX_SLOT == 0);

        MOTOR_RM m3508_4(4, nullptr, RM_M3508);
        CHECK(m3508_4.RX_ID == 0x204);
        CHECK(m3508_4.TX_ID == 0x200);
        CHECK(m3508_4.TX_SLOT == 3);

        MOTOR_RM m3508_5(5, nullptr, RM_M3508);
        CHECK(m3508_5.RX_ID == 0x205);
        CHECK(m3508_5.TX_ID == 0x1FF);
        CHECK(m3508_5.TX_SLOT == 0);

        MOTOR_RM m3508_8(8, nullptr, RM_M3508);
        CHECK(m3508_8.RX_ID == 0x208);
        CHECK(m3508_8.TX_ID == 0x1FF);
        CHECK(m3508_8.TX_SLOT == 3);

        MOTOR_RM gm_1(1, nullptr, RM_GM6020);
        CHECK(gm_1.RX_ID == 0x205);
        CHECK(gm_1.TX_ID == 0x1FF);
        CHECK(gm_1.TX_SLOT == 0);

        MOTOR_RM gm_5(5, nullptr, RM_GM6020);
        CHECK(gm_5.RX_ID == 0x209);
        CHECK(gm_5.TX_ID == 0x2FF);
        CHECK(gm_5.TX_SLOT == 0);

        MOTOR_RM gm_7(7, nullptr, RM_GM6020);
        CHECK(gm_7.RX_ID == 0x20B);
        CHECK(gm_7.TX_ID == 0x2FF);
        CHECK(gm_7.TX_SLOT == 2);
    }

    // ── ② 反馈解包 ──────────────────────────────────────────────
    std::printf("[2] feedback decode\n");
    {
        MOTOR_RM m(1, nullptr, RM_M3508);
        CHECK(m.RM_update() == RM_ERROR);   // 没有反馈
        CHECK(m.online == false);

        const can_frame f = make_feedback(0x201, 4096, -100, 8192, 42);
        CHECK(m.RM_update(f) == RM_OK);
        CHECK(m.online == true);
        CHECK(m.rx_cnt == 1);
        CHECK(m.ecd == 4096);
        CHECK_NEAR(m.angle, PI, 1e-4);
        CHECK(m.speed_rpm == -100);
        CHECK_NEAR(m.speed_rad_s, -100.0 * 2.0 * PI / 60.0, 1e-4);
        CHECK(m.current_raw == 8192);
        CHECK_NEAR(m.current_a, 10.0, 1e-4);
        CHECK_NEAR(m.torque, 3.0, 1e-4);
        CHECK(m.temperature == 42);

        // CAN ID 不匹配
        const can_frame bad = make_feedback(0x202, 0, 0, 0, 0);
        CHECK(m.RM_update(bad) == RM_ERROR);
        CHECK(m.rx_cnt == 1);
    }

    // ── ③ 控制量限幅与换算 ──────────────────────────────────────
    std::printf("[3] command scaling / clamp\n");
    {
        MOTOR_RM m3508(1, nullptr, RM_M3508);
        CHECK(m3508.RM_SetCurrent(10.0f) == RM_OK);
        CHECK(m3508.cmd_raw == 8192);
        CHECK_NEAR(m3508.cmd, 10.0, 1e-5);
        CHECK(m3508.RM_SetCurrent(100.0f) == RM_OK);
        CHECK(m3508.cmd_raw == 16384);
        CHECK_NEAR(m3508.cmd, 20.0, 1e-5);
        CHECK(m3508.RM_SetCurrent(-100.0f) == RM_OK);
        CHECK(m3508.cmd_raw == -16384);
        CHECK(m3508.RM_SetVoltage(12.0f) == RM_ERROR); // 型号不支持

        MOTOR_RM m2006(1, nullptr, RM_M2006);
        CHECK(m2006.RM_SetCurrent(5.0f) == RM_OK);
        CHECK(m2006.cmd_raw == 5000);
        CHECK(m2006.RM_SetCurrent(100.0f) == RM_OK);
        CHECK(m2006.cmd_raw == 10000);

        MOTOR_RM gm(1, nullptr, RM_GM6020);
        CHECK(gm.RM_SetVoltage(12.0f) == RM_OK);
        CHECK(gm.cmd_raw == 12500);
        CHECK_NEAR(gm.cmd, 12.0, 1e-5);
        CHECK(gm.RM_SetVoltage(100.0f) == RM_OK);
        CHECK(gm.cmd_raw == 25000);
        CHECK(gm.RM_SetVoltage(-100.0f) == RM_OK);
        CHECK(gm.cmd_raw == -25000);
        CHECK(gm.RM_SetCurrent(1.0f) == RM_ERROR); // GM6020 不走电流控制

        CHECK(gm.RM_SetRaw(32767) == RM_OK);
        CHECK(gm.cmd_raw == 25000);
        CHECK(gm.RM_SetRaw(-32768) == RM_OK);
        CHECK(gm.cmd_raw == -25000);
    }

    // ── ④ 控制帧打包 ────────────────────────────────────────────
    std::printf("[4] RM_PackFrame\n");
    {
        const int16_t raw[4] = {0x1234, -1, 0x7FFF, -32768};
        const can_frame f = MOTOR_RM::RM_PackFrame(0x200, raw);
        CHECK(f.can_id == 0x200);
        CHECK(f.len == 8);
        CHECK(f.data[0] == 0x12 && f.data[1] == 0x34);
        CHECK(f.data[2] == 0xFF && f.data[3] == 0xFF);
        CHECK(f.data[4] == 0x7F && f.data[5] == 0xFF);
        CHECK(f.data[6] == 0x80 && f.data[7] == 0x00);

        // 无总线时不发送
        CHECK(MOTOR_RM::RM_SendFrame(nullptr, 0x200, raw) == RM_ERROR);
        std::vector<MOTOR_RM *> empty;
        CHECK(MOTOR_RM::RM_SendAll(nullptr, empty) == RM_ERROR);
    }

    // ── ⑤ 看门狗 ────────────────────────────────────────────────
    std::printf("[5] watch_dog / run_dog\n");
    {
        MOTOR_RM w(1, nullptr, RM_M3508);
        w.watch_dog_timeout = 3;
        w.online = true;

        CHECK(w.watch_dog() == RM_OK);
        CHECK(w.watch_dog() == RM_OK);
        CHECK(w.watch_dog_cnt == 2);
        CHECK(w.online == true);

        CHECK(w.watch_dog() == RM_ERROR);   // 第 3 次超时
        CHECK(w.online == false);

        w.run_dog();
        CHECK(w.watch_dog_cnt == 0);
        CHECK(w.online == true);

        w.watch_dog_timeout = 0;            // 关闭看门狗
        w.watch_dog_cnt = 0;
        for (int i = 0; i < 10; ++i)
            CHECK(w.watch_dog() == RM_OK);
        CHECK(w.watch_dog_cnt == 0);
    }

    if (g_fail == 0)
    {
        std::printf("\n全部单元测试通过 ✅\n");
        return 0;
    }
    std::printf("\n%d 项失败 ❌\n", g_fail);
    return 1;
}
