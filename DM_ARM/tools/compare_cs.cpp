// 对比 cs.c（固件里手调的重力补偿）与 GravityComp.cpp 的电机侧力矩。
//
//   g++ -O2 -std=c++17 $(pkg-config --cflags eigen3) -I DM_ARM/inc DM_ARM/tools/compare_cs.cpp DM_ARM/src/GravityComp.cpp -o /tmp/compare_cs
//   /tmp/compare_cs
//
// 前提：main.cpp 的 can0_rx_callback 已经把 g_arm 写成 cs.c 的 fk_motor_angle，
//       所以两边的输入是同一个量，不需要再做符号/传动比的换算：
//         a1 = g_arm[1]                （cs.c: −(mang1 − 1.5651)）
//         a2 = g_arm[2]                （cs.c: (mang2 + 0.4566)/1.5）
//         a3 = g_arm[3]
//         a4 = g_arm[4]                （cs.c: mang4 − 0.0449175835）
//         b4 = g_arm[4] + 0.0449175835 （cs.c 的第二项用的是 mang4，不是 a4）
//       两套模型的"零位"仍然不同（URDF 是 CAD 装配姿态，cs.c 是台大 0°），
//       所以分两步看：① 直接减（证明不可直接比）；
//                    ② 单关节整圈扫描，比幅值、最优零点平移 δ、以及同号率。
#include "GravityComp.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace
{
constexpr double PI = 3.14159265358979323846;
constexpr double K4_OFF = 0.0449175835;   // cs.c 里 J5 的 mang4 偏置

// cs.c 的四条公式，原样移植（tau[1..4] 对应 J2..J5）
void cs_torque(double a1, double a2, double a3, double a4, double b4, double tau[6])
{
    const double pr  = a1 + a2 - PI / 2.0;                                   // J2 绝对角
    const double t2  = std::cos(pr) * 4.6 + (-(std::cos(pr + b4) * -0.8) - 0.2);
    const double t1  = std::cos(a1) * -15.0 + (-(t2 * 1.5) - 0.5);
    const double R   = a3 + PI;
    const double RP  = a4;
    const double t3  = std::sin(R) * std::cos(pr) * std::sin(RP) * -0.05;
    const double ang = std::atan2(std::sin(pr) * std::cos(R), std::cos(pr)) + RP;
    const double t4  = std::cos(ang) * std::cos(R) * -0.45;

    for (int i = 0; i < 6; ++i) tau[i] = 0.0;
    tau[1] = t1; tau[2] = t2; tau[3] = t3; tau[4] = t4;
}

// g_arm 的第 m 个分量扫描到 q 时，cs.c 的五个输入是什么（其余关节置 0）
void cs_input(int m, double q, double& a1, double& a2, double& a3, double& a4, double& b4)
{
    a1 = 0; a2 = 0; a3 = 0; a4 = 0; b4 = 0;
    if      (m == 1) a1 = q;
    else if (m == 2) a2 = q;
    else if (m == 3) a3 = q;
    else             { a4 = q; b4 = q + K4_OFF; }
}

struct Fit { double amp, phase, dc; };

Fit fit_harmonic(const std::vector<double>& q, const std::vector<double>& y)
{
    const int n = static_cast<int>(q.size());
    double a = 0, b = 0, m = 0;
    for (int i = 0; i < n; ++i)
    {
        a += y[i] * std::cos(q[i]);
        b += y[i] * std::sin(q[i]);
        m += y[i];
    }
    a *= 2.0 / n; b *= 2.0 / n; m /= n;
    return {std::hypot(a, b), std::atan2(-b, a), m};
}
} // namespace

int main()
{
    arm::GravityComp gc;
    gc.set_gain(1.0);
    gc.set_clamp(false);

    // ── ① 直接相减：说明"不可直接比" ───────────────────────────────────
    std::printf("① 同一组 g_arm 输入直接相减（未对齐零点）\n");
    std::printf("%-7s %9s %9s %9s\n", "motor", "GC", "cs.c", "差");
    const double probe[][4] = {{0, 0, 0, 0}, {-0.5, 1.0, 0.5, -0.5}, {1.0, -1.0, 0.8, 0.3}};
    for (const auto& p : probe)
    {
        float qm[6] = {0.0f, (float)p[0], (float)p[1], (float)p[2], (float)p[3], 0.0f};
        float tg[6];
        gc.compute(qm, tg);

        double tc[6] = {0, 0, 0, 0, 0, 0};
        for (int m = 1; m <= 4; ++m)
        {
            double a1, a2, a3, a4, b4, one[6];
            cs_input(m, p[m - 1], a1, a2, a3, a4, b4);
            // cs.c 的四条公式是耦合的，必须整组求值；这里把其它关节置 0 后逐个取
            double aa1 = 0, aa2 = 0, aa3 = 0, aa4 = 0, bb4 = 0;
            if (m == 1) aa1 = p[0];
            if (m == 2) aa2 = p[1];
            if (m == 3) aa3 = p[2];
            if (m == 4) { aa4 = p[3]; bb4 = p[3] + K4_OFF; }
            cs_torque(aa1, aa2, aa3, aa4, bb4, one);
            tc[m] = one[m];
        }

        std::printf("q=[%5.2f %5.2f %5.2f %5.2f]\n", p[0], p[1], p[2], p[3]);
        for (int m = 1; m <= 4; ++m)
            std::printf("%-7d %9.3f %9.3f %9.3f\n", m, tg[m], tc[m], tg[m] - tc[m]);
    }

    // ── ② 单关节整圈扫描：幅值 + 最优零点平移 + 同号率 ─────────────────
    std::printf("\n② 每个关节单独扫 [-180°,180°]（g_arm 单位，其余置 0）\n");
    std::printf("%-4s %8s %8s %7s %9s %9s %8s %9s\n",
                "关节", "GC幅值", "cs幅值", "A比", "最佳δ°", "对齐后RMS", "同号率", "δ=0同号率");

    const int    motor[4] = {1, 2, 3, 4};
    const char*  name[4]  = {"J2", "J3", "J4", "J5"};
    const int    N = 721;

    for (int k = 0; k < 4; ++k)
    {
        const int m = motor[k];
        std::vector<double> q(N), g(N), c(N);
        for (int i = 0; i < N; ++i)
        {
            q[i] = -PI + 2 * PI * i / (N - 1);

            float qm[6] = {0, 0, 0, 0, 0, 0};
            qm[m] = (float)q[i];
            float tg[6];
            gc.compute(qm, tg);
            g[i] = tg[m];

            double a1, a2, a3, a4, b4, tc[6];
            cs_input(m, q[i], a1, a2, a3, a4, b4);
            cs_torque(a1, a2, a3, a4, b4, tc);
            c[i] = tc[m];
        }

        const Fit fg = fit_harmonic(q, g), fc = fit_harmonic(q, c);

        double best = 1e18, best_d = 0.0, best_same = 0.0, same0 = 0.0;
        for (int j = 0; j < 1440; ++j)
        {
            const double dd = -PI + 2 * PI * j / 1440.0;
            double s2 = 0;
            int same = 0;
            for (int i = 0; i < N; ++i)
            {
                double a1, a2, a3, a4, b4, tc[6];
                cs_input(m, q[i] + dd, a1, a2, a3, a4, b4);
                cs_torque(a1, a2, a3, a4, b4, tc);
                s2 += (g[i] - tc[m]) * (g[i] - tc[m]);
                if ((g[i] >= 0) == (tc[m] >= 0)) ++same;
                if (j == 720 && (g[i] >= 0) == (tc[m] >= 0)) ++same0;   // dd = 0
            }
            const double rms = std::sqrt(s2 / N);
            if (rms < best) { best = rms; best_d = dd; best_same = 100.0 * same / N; }
        }

        std::printf("%-4s %8.3f %8.3f %7.3f %9.1f %9.3f %7.1f%% %8.1f%%\n",
                    name[k], fg.amp, fc.amp, fc.amp > 1e-6 ? fg.amp / fc.amp : 0.0,
                    best_d * 180 / PI, best, best_same, 100.0 * same0 / N);
    }

    std::printf("\n注1：最佳δ = 让两条曲线最贴近的常数平移；若要对齐 cs.c，kAngleOffset[k] ≈ δ。\n");
    std::printf("注2：余弦型曲线对 δ → δ+180° 与“整体反号”不可区分，δ 只能靠真机零点标定定稿。\n");
    return 0;
}
