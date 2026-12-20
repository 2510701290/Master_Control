// 离线自测：静止（q̇=q̈=0）时 DynamicsComp（纯动态项）应输出全 0；
// 动态时与 Pinocchio 的 (rnea − gravity) 逐位对拍（tools/test_dynamics.py）。
//
// 用法（Python 对拍）：python3 tools/test_dynamics.py
// 快速自检（静止应全 0）：g++ -O2 -std=c++17 $(pkg-config --cflags eigen3) -I inc src/DynamicsComp.cpp src/GravityComp.cpp tools/test_dynamics.cpp -o /tmp/test_dynamics

#include "DynamicsComp.hpp"
#include "GravityComp.hpp"

#include <cmath>
#include <cstdio>

int main(int argc, char **argv)
{
    if (argc == 1)
    {
        // ── 静止自检：纯动态项静止时应全 0 ────────────────────────────
        arm::DynamicsComp dyn;

        const float q0[][6] = {
            {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
            {-0.151f, 1.595f, 0.043f, -0.079f, -0.046f, 0.317f},
            {-0.320f, 1.640f, -0.092f, 1.578f, -1.560f, 0.265f},
        };
        const float qd[6] = {0, 0, 0, 0, 0, 0};
        const float qdd[6] = {0, 0, 0, 0, 0, 0};

        double worst = 0.0;
        for (const auto &q : q0)
        {
            float td[6];
            dyn.compute(q, qd, qdd, td);
            for (int i = 0; i < 6; ++i)
            {
                const double e = std::fabs(td[i]);
                if (e > worst) worst = e;
            }
        }
        std::printf("静止输出最大绝对值 = %.3e N·m（纯动态项应为 0）\n", worst);
        return (worst < 1e-3) ? 0 : 2;
    }

    // ── stdin 对拍：n 组，每组 6 q + 6 qd + 6 qdd + 6 tau_ref ─────────
    int n = 0;
    if (std::scanf("%d", &n) != 1 || n <= 0)
        return 1;

    arm::DynamicsComp dyn;
    dyn.set_clamp(false);

    double worst = 0.0;
    for (int i = 0; i < n; ++i)
    {
        float q[6], qd[6], qdd[6], tau[6];
        double ref[6];
        for (int j = 0; j < 6; ++j) if (std::scanf("%f", &q[j]) != 1) return 1;
        for (int j = 0; j < 6; ++j) if (std::scanf("%f", &qd[j]) != 1) return 1;
        for (int j = 0; j < 6; ++j) if (std::scanf("%f", &qdd[j]) != 1) return 1;
        for (int j = 0; j < 6; ++j) if (std::scanf("%lf", &ref[j]) != 1) return 1;

        dyn.compute(q, qd, qdd, tau);
        for (int j = 0; j < 6; ++j)
        {
            const double e = std::fabs(tau[j] - ref[j]);
            if (e > worst) worst = e;
        }
    }
    std::printf("样本 %d 个 | 最大误差 %.3e N·m\n", n, worst);
    return (worst < 1e-2) ? 0 : 2;
}
