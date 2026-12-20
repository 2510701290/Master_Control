// 单点查询：给定 6 个电机侧角度/速度/加速度，打印完整逆动力学（RNEA）结果。
//
// 编译：g++ -O2 -std=c++17 $(pkg-config --cflags eigen3) -I inc src/DynamicsComp.cpp tools/dynamics_pose.cpp -o /tmp/dynamics_pose
// 用法：/tmp/dynamics_pose q1 q2 q3 q4 q5 q6 qd1 ... qd6 qdd1 ... qdd6

#include "DynamicsComp.hpp"
#include "ArmParams.hpp"

#include <cstdio>
#include <cstdlib>

int main(int argc, char **argv)
{
    if (argc != 19)
    {
        std::printf("用法: %s q1..q6 qd1..qd6 qdd1..qdd6（电机侧角度/速度/加速度）\n", argv[0]);
        return 1;
    }

    float q[arm::DynamicsComp::kMotor], qd[6], qdd[6];
    for (int i = 0; i < 6; ++i) q[i]   = static_cast<float>(std::atof(argv[1 + i]));
    for (int i = 0; i < 6; ++i) qd[i]  = static_cast<float>(std::atof(argv[7 + i]));
    for (int i = 0; i < 6; ++i) qdd[i] = static_cast<float>(std::atof(argv[13 + i]));

    arm::DynamicsComp dyn;
    dyn.set_gain(1.0);

    float tau[6];
    if (!dyn.compute(q, qd, qdd, tau))
    {
        std::printf("输入非法\n");
        return 2;
    }

    static const char *name[7] = {"Joint_1", "Joint_2", "Joint_3", "Joint_3_1",
                                  "Joint_4", "Joint_5", "Joint_6"};

    std::printf("电机侧下发值（MIT 帧第 6 参）：[");
    for (int i = 0; i < 6; ++i)
        std::printf("%.4f%s", tau[i], i < 5 ? ", " : "");
    std::printf("] N·m\n");
    return 0;
}
