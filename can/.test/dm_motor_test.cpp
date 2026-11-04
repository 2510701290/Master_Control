// SPDX-License-Identifier: GPL-3.0
// MOTOR_DM 纯逻辑单元测试：不需要 CAN 硬件、不需要总线，只验证
//   ① float_to_uint / uint_to_float 的边界、夹取和往返
//   ② 没有反馈时 DM_update() 报错
//   ③ MIT 的使能闸门（ERR != 1 时不发）
//   ④ ±π 多圈累加
//   ⑤ ±4π 多圈累加
//   ⑥ watch_dog / run_dog 看门狗
// 编译命令见 README 3.6 节。

#include "DM_Motor.hpp"

#include <cmath>
#include <cstdio>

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

int main()
{
    const float PI_F = 3.1415926f;

    // ── ① 量程映射 ──────────────────────────────────────────────
    std::printf("[1] float_to_uint / uint_to_float\n");
    {
        CHECK(float_to_uint(-PI_F, -PI_F, PI_F, 16) == 0);
        CHECK(float_to_uint(PI_F, -PI_F, PI_F, 16) == 65535);
        CHECK(float_to_uint(0.0f, -PI_F, PI_F, 16) == 32767);   // 向下取整
        // 越界必须被夹住，不能回绕
        CHECK(float_to_uint(999.0f, -PI_F, PI_F, 16) == 65535);
        CHECK(float_to_uint(-999.0f, -PI_F, PI_F, 16) == 0);

        CHECK(uint_to_float(0, -PI_F, PI_F, 16) < -PI_F + 1e-4f);
        CHECK(uint_to_float(65535, -PI_F, PI_F, 16) > PI_F - 1e-4f);
        CHECK_NEAR(uint_to_float(32767, -PI_F, PI_F, 16), 0.0, 1e-3);

        // 12 位量程：速度 ±30、力矩 ±10
        CHECK(float_to_uint(-30.0f, -30.0f, 30.0f, 12) == 0);
        CHECK(float_to_uint(30.0f, -30.0f, 30.0f, 12) == 4095);
        CHECK(float_to_uint(0.0f, -30.0f, 30.0f, 12) == 2047);
        CHECK(float_to_uint(0.0f, -10.0f, 10.0f, 12) == 2047);

        // 往返误差不超过 1 个 LSB
        const float xs[] = {-9.9f, -5.0f, -1.0f, 0.0f, 1.0f, 5.0f, 9.9f};
        for (float x : xs) {
            const int q = float_to_uint(x, -10.0f, 10.0f, 12);
            CHECK_NEAR(uint_to_float(q, -10.0f, 10.0f, 12), x, 20.0f / 4095.0f);
        }
    }

    // 没有总线对象：只测纯逻辑，不碰 socket
    MOTOR_DM m(0x11, 0x01, static_cast<MotorsSocketCAN *>(nullptr));

    // ── ② 没有反馈 ──────────────────────────────────────────────
    std::printf("[2] DM_update 无反馈\n");
    {
        CHECK(m.rx_frame.can_id == 0xFFFF);
        CHECK(m.DM_update() == DM_ERROR);
        // ID 不匹配也必须报错
        m.rx_frame.can_id = 0x02;
        m.rx_frame.len = 8;
        CHECK(m.DM_update() == DM_ERROR);
    }

    // ── ③ MIT 使能闸门 ──────────────────────────────────────────
    std::printf("[3] DM_MIT 闸门\n");
    {
        m.ERR = 0;
        CHECK(m.DM_MIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f) == DM_ERROR);
        CHECK(m.DM_FD_MIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f) == DM_ERROR);
        CHECK(m.motor_send_error_cnt == 0);   // 闸门挡住，不算发送失败
    }

    // ── ④ ±π 多圈累加 ───────────────────────────────────────────
    std::printf("[4] update_PI_mang_inf_basic_zeromang\n");
    {
        MOTOR_DM t(0x12, 0x02, static_cast<MotorsSocketCAN *>(nullptr));
        t.mang = 3.0f;
        t.update_PI_mang_inf_basic_zeromang();       // 第一次：只记 Last_mang
        CHECK(t.first == 1);
        CHECK(t.motor_number == 0);
        CHECK_NEAR(t.mang_inf, 3.0, 1e-6);

        t.mang = -3.0f;                               // -6 < -π，正向过圈
        t.update_PI_mang_inf_basic_zeromang();
        CHECK(t.motor_number == 1);
        CHECK_NEAR(t.mang_inf, 2.0 * PI_F - 3.0, 1e-5);

        t.mang = -2.0f;                               // 不回绕，只更新 mang_inf
        t.update_PI_mang_inf_basic_zeromang();
        CHECK(t.motor_number == 1);
        CHECK_NEAR(t.mang_inf, 2.0 * PI_F - 2.0, 1e-5);
    }

    // ── ⑤ ±4π 多圈累加 ──────────────────────────────────────────
    std::printf("[5] update_4PI_mang_inf_basic_zeromang\n");
    {
        MOTOR_DM t(0x13, 0x03, static_cast<MotorsSocketCAN *>(nullptr));
        t.mang = 10.0f;
        t.update_4PI_mang_inf_basic_zeromang();
        CHECK(t.motor_number == 0);

        t.mang = -10.0f;                              // -20 < -4π，正向过圈
        t.update_4PI_mang_inf_basic_zeromang();
        CHECK(t.motor_number == 1);
        CHECK_NEAR(t.mang_inf, 8.0 * PI_F - 10.0, 1e-4);
    }


    // ── ⑥ 看门狗 ──────────────────────────────────────────────
    std::printf("[6] watch_dog / run_dog\n");
    {
        MOTOR_DM w(0x14, 0x04, static_cast<MotorsSocketCAN *>(nullptr));
        w.watch_dog_timeout = 3;
        w.ERR = 1;

        w.watch_dog();
        w.watch_dog();
        CHECK(w.watch_dog_cnt == 2);
        CHECK(w.ERR == 1);              // 还没到阈值，不报错

        w.watch_dog();                  // 第 3 次超时
        CHECK(w.ERR == 0x0D);           // 通讯丢失

        w.run_dog();                    // 喂狗清零
        CHECK(w.watch_dog_cnt == 0);

        // 真实故障码不被看门狗覆盖
        w.ERR = 0x08;
        for (int i = 0; i < 10; ++i) w.watch_dog();
        CHECK(w.ERR == 0x08);

        // timeout = 0 关闭看门狗
        w.watch_dog_timeout = 0;
        w.watch_dog_cnt = 0;
        for (int i = 0; i < 10; ++i) w.watch_dog();
        CHECK(w.watch_dog_cnt == 0);
        CHECK(w.ERR == 0x08);
    }

    if (g_fail == 0) {
        std::printf("\n全部单元测试通过 ✅\n");
        return 0;
    }
    std::printf("\n%d 项失败 ❌\n", g_fail);
    return 1;
}
