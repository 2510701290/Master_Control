#ifndef GRAVITY_COMP_HPP
#define GRAVITY_COMP_HPP

// ═══════════════════════════════════════════════════════════════════════════
//  六轴机械臂重力补偿（1kHz 可用，无内存分配、无锁、无 IO、不依赖 ROS）
//
//  公式（一次算完 7 个关节，不用 Newton-Euler 递推）：
//
//      势能   V(q) = -Σ_k m_k · (g · c_k(q))
//      关节   τ_i  = ∂V/∂q_i
//      雅可比 ∂c_k/∂q_i = a_i × (c_k − p_i)      （k 属于 i 的子树时）
//
//  代入得每个关节的重力项只跟"它下游那几根连杆的总质量矩"有关：
//
//      τ_i = (a_i × g) · ( S_i − M_i · p_i )
//      S_i = Σ_{k∈subtree(i)} m_k c_k      （质量加权质心位置，世界系）
//      M_i = Σ_{k∈subtree(i)} m_k
//      p_i = 关节 i 的原点（世界系），a_i = 关节 i 的轴（世界系）
//
//  所以：一次正运动学（拿到每根连杆质心的世界位置）→ 自下而上累加 S/M
//        → 每个关节一个三维点积。7 个关节约 200 次浮点运算，微秒级。
//
//  四连杆：URDF 里是 Joint_2 → Link_2 → {Link_3, Link_3_1}，
//  Link_3_1 通过四连杆被约束成 q_3_1 = −q_2（<mimic multiplier="-1">）。
//  从动关节不接电机，但它有质量，重力矩得算进驱动它的 joint_2：
//      τ_2 ← τ_2 + ∂q_3_1/∂q_2 · τ_3_1 = τ_2 − τ_3_1
//  这是软件"剪开闭环 + 投影"的那一步，E 矩阵只有一行非零。
//
//  电机侧：J3 经 1.5:1 带传动，q_joint = q_motor / 1.5，故 τ_motor = τ_joint / 1.5。
//  换算表在 ArmParams.hpp 的 kScale / kOffset / kMotorJoint 里。
// ═══════════════════════════════════════════════════════════════════════════

#include <Eigen/Core>

#include <cstddef>

namespace arm {

class GravityComp
{
public:
    static constexpr int kMotor = 6;   // 电机数（对外）

    GravityComp() noexcept;

    // 每个控制周期调一次。
    //   q_motor[i]   : 第 i 台电机的关节角 [rad]（ArmState 的 pos，已减 zero_）
    //   tau_motor[i] : 输出，MIT 帧第 6 个参数（FF 力矩）要填的值 [N·m]，电机侧
    // 返回 false 表示输入非法（NaN/Inf），此时输出被写成 0，调用方应保持 0 输出。
    bool compute(const float q_motor[kMotor], float tau_motor[kMotor]) noexcept;

    // 调试用：把中间量吐出来（关节侧，7 维，含从动的四连杆关节）。
    //   q_joint[7]    : 换算到模型侧的关节角
    //   tau_joint[7]  : 关节侧重力矩（未投影、未做电机换算）
    //   s[7], m[7]    : 每个关节子树的质量矩 / 质量，可选传 nullptr
    void debug(const float q_motor[kMotor],
               double      q_joint[7],
               double      tau_joint[7],
               double      s[7] = nullptr,
               double      m[7] = nullptr) noexcept;

    // 增益：调试时先跑 0.3，稳了再 1.0（对应 P1/P2 阶段）
    void   set_gain(double g) noexcept { gain_ = g; }
    double gain() const noexcept { return gain_; }

    // 力矩限幅开关（默认开）：输出按 ArmParams.hpp 的 kTorqueLimit 截断
    void set_clamp(bool on) noexcept { clamp_ = on; }

private:
    // 正运动学 + 子树累加 + 重力矩 + 四连杆投影，一把算完。
    // q_joint、tau_joint 都是关节侧（7 维，已含从动关节的折回）。
    bool solve(const float q_motor[kMotor], double q_joint[7], double tau_joint[7]) noexcept;

    double gain_  = 1.0;
    bool   clamp_ = true;

    // 每关节的固定旋转（父连杆系 → 关节系），构造函数里从 rpy 算好
    Eigen::Matrix3d r_rpy_[7]{};

    // 解算中间量放成员里：不占线程栈、反复调用时缓存友好
    Eigen::Vector3d p_[7]{};   // 关节原点（世界系）
    Eigen::Matrix3d r_[7]{};   // 子连杆系姿态（世界系）
    Eigen::Vector3d a_[7]{};   // 关节轴（世界系）
    Eigen::Vector3d c_[7]{};   // 子连杆质心（世界系）
    Eigen::Vector3d s_[7]{};   // 子树质量矩 Σ m_k c_k
    double          m_[7]{};   // 子树质量 Σ m_k
};

} // namespace arm

#endif // GRAVITY_COMP_HPP
