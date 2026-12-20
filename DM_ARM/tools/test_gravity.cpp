// 离线自测：把 GravityComp 的输出和 Pinocchio 的 rnea（重力项）逐位比较。
// 不参与主程序编译（不在 src/ 里，CMake 的 glob 收不到）。
//
// 编译：g++ -O2 -std=c++17 $(pkg-config --cflags eigen3) -I inc src/GravityComp.cpp tools/test_gravity.cpp -o /tmp/test_gravity
// 用法：python3 tools/test_gravity.py     （自己造样本、自己喂、自己判）
//
// 输入（stdin）：第一行 n；之后每行 6 个电机角 + 6 个参考力矩
// 输出：最大误差；误差 > 1e-3 N·m 时返回码 2

#include "GravityComp.hpp"

#include <cmath>
#include <cstdio>

int main()
{
    int n = 0;
    if (std::scanf("%d", &n) != 1 || n <= 0)
    {
        std::printf("输入格式：n，然后 n 行，每行 6 个 q_motor + 6 个 tau_ref\n");
        return 1;
    }

    arm::GravityComp gc;
    double worst = 0.0;
    int worst_case = -1;
    double sum_abs = 0.0, max_abs = 0.0;

    for (int i = 0; i < n; ++i)
    {
        float q[arm::GravityComp::kMotor];
        float tau[arm::GravityComp::kMotor];
        double ref[arm::GravityComp::kMotor];

        for (int j = 0; j < 6; ++j)
            if (std::scanf("%f", &q[j]) != 1) return 1;
        for (int j = 0; j < 6; ++j)
            if (std::scanf("%lf", &ref[j]) != 1) return 1;

        gc.compute(q, tau);

        for (int j = 0; j < 6; ++j)
        {
            const double e = std::fabs(tau[j] - ref[j]);
            sum_abs += e;
            if (std::fabs(ref[j]) > max_abs) max_abs = std::fabs(ref[j]);
            if (e > worst) { worst = e; worst_case = i; }
        }
    }

    std::printf("样本 %d 个 | 最大误差 %.3e N·m（第 %d 组）| 平均 %.3e | 参考量级 max|τ|=%.3f\n",
                n, worst, worst_case, sum_abs / (6.0 * n), max_abs);
    return (worst < 1e-3) ? 0 : 2;
}
