// 单点查询：给定 6 个电机侧角度，打印模型会算出的重力矩。
// 用途：上电前先离线核对——把臂摆到某个姿态、从日志里读 6 个角、算一下应该出多大力，
//       再跟"实际需要的保持力矩"（kp·e_ss）比，能快速判断符号/零点/量级对不对。
//
// 编译：g++ -O2 -std=c++17 $(pkg-config --cflags eigen3) -I inc src/GravityComp.cpp tools/gravity_pose.cpp -o /tmp/gravity_pose
// 用法：/tmp/gravity_pose 0 0 0 0 0 0
//       /tmp/gravity_pose -0.3 0.4 0.6 0 0 0

#include "GravityComp.hpp"
#include "ArmParams.hpp"

#include <cstdio>
#include <cstdlib>

int main(int argc, char **argv)
{
    if (argc != 7)
    {
        std::printf("用法: %s q1 q2 q3 q4 q5 q6    （电机侧角度，弧度）\n", argv[0]);
        std::printf("      这里的角就是 g_arm 里的角（= cs.c 的 fk_motor_angle），不是 mang_inf\n");
        return 1;
    }

    float q[arm::GravityComp::kMotor];
    for (int i = 0; i < arm::GravityComp::kMotor; ++i)
        q[i] = static_cast<float>(std::atof(argv[i + 1]));

    arm::GravityComp gc;
    gc.set_gain(1.0);

    float tau[arm::GravityComp::kMotor];
    double qj[7], tj[7], s[7], m[7];
    if (!gc.compute(q, tau))
    {
        std::printf("输入非法\n");
        return 2;
    }
    gc.debug(q, qj, tj, s, m);

    static const char *name[7] = {"Joint_1", "Joint_2", "Joint_3", "Joint_3_1",
                                  "Joint_4", "Joint_5", "Joint_6"};

    std::printf("\n%-10s %10s %12s %12s %10s\n", "关节", "电机侧[rad]", "模型侧[rad]", "重力矩[N·m]", "子树质量[kg]");
    std::printf("%s\n", "──────────────────────────────────────────────────────────────────");
    for (int j = 0; j < 7; ++j)
    {
        int mi = -1;
        for (int k = 0; k < 6; ++k)
            if (arm_params::kMotorJoint[k] == j) mi = k;

        if (mi >= 0)
            std::printf("%-10s %10.4f %12.4f %12.3f %10.3f\n", name[j], q[mi], qj[j], tj[j], m[j]);
        else
            std::printf("%-10s %10s %12.4f %12.3f %10.3f\n", name[j], "(随J2)", qj[j], tj[j], m[j]);
    }

    std::printf("\n电机侧下发值（MIT 帧第 6 参）：[");
    for (int i = 0; i < 6; ++i)
        std::printf("%.3f%s", tau[i], i < 5 ? ", " : "");
    std::printf("] N·m\n\n");
    return 0;
}
