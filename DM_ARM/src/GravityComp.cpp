#include "GravityComp.hpp"
#include "ArmParams.hpp"

#include <Eigen/Geometry>

#include <cmath>

namespace arm {
namespace {

constexpr int kN = arm_params::kJoint;   // 7（6 受控 + 1 从动）

inline Eigen::Vector3d to_vec3(const double v[3]) noexcept
{
    return Eigen::Vector3d(v[0], v[1], v[2]);
}

// URDF 的 rpy = 固定轴 XYZ 欧拉角：R = Rz(yaw) · Ry(pitch) · Rx(roll)
inline Eigen::Matrix3d rpy_to_mat(const double rpy[3]) noexcept
{
    return (Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ())
          * Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY())
          * Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

} // namespace

GravityComp::GravityComp() noexcept
{
    static_assert(kN == 7, "ArmParams 的关节数变了，这里的三维数组长度也要跟着改");
    static_assert(arm_params::kMotor == 6, "电机数变了，接口的 6 也要跟着改");

    for (int j = 0; j < kN; ++j)
        r_rpy_[j] = rpy_to_mat(arm_params::kJoints[j].rpy);
}

bool GravityComp::solve(const float q_motor[kMotor], double q_joint[7], double tau_joint[7]) noexcept
{
    // ── 1. 电机角 → 模型关节角 ─────────────────────────────────────────
    // g_arm 里已经是台大 DH 零位下的关节角（回调里减过零点、J3 除过 1.5），
    // 这里做仿射换算 q_urdf = scale * q_motor + offset：scale 管方向，
    // offset 管台大零位与 CAD 零位之间那块固定偏置。传动比留到出力矩那步。
    for (int m = 0; m < kMotor; ++m)
    {
        const double q = static_cast<double>(arm_params::kAngleScale[m]) * q_motor[m]
                       + static_cast<double>(arm_params::kAngleOffset[m]);
        if (!std::isfinite(q))
            return false;
        q_joint[arm_params::kMotorJoint[m]] = q;
    }
    // 四连杆从动件：q_3_1 = −q_2（mimic），不接电机
    q_joint[arm_params::kMimicIndex] =
        arm_params::kMimicMult * q_joint[arm_params::kMimicJoint] + arm_params::kMimicOffset;

    // ── 2. 正运动学：关节原点 p / 轴 a / 子连杆姿态 r / 质心 c ──────────
    for (int j = 0; j < kN; ++j)
    {
        const auto &J = arm_params::kJoints[j];
        const int par = J.parent;

        // 父连杆系的位姿；根关节挂在 base_link（世界系）上
        const Eigen::Matrix3d *Rp = (par < 0) ? nullptr : &r_[par];
        const Eigen::Vector3d *pp = (par < 0) ? nullptr : &p_[par];

        // p_j = p_父 + R_父 · xyz
        const Eigen::Vector3d xyz = to_vec3(J.xyz);
        p_[j] = (pp ? *pp : Eigen::Vector3d::Zero())
              + (Rp ? (*Rp * xyz) : xyz);

        // R_jointframe = R_父 · R_rpy
        const Eigen::Matrix3d Rjf = Rp ? (*Rp * r_rpy_[j]) : r_rpy_[j];

        // 轴在世界系里的方向（绕自身轴转，方向不变）
        const Eigen::Vector3d axis = to_vec3(J.axis);
        a_[j] = Rjf * axis;

        // 子连杆姿态 = R_jointframe · Rot(axis, q_j)
        const Eigen::Matrix3d Rq =
            Eigen::AngleAxisd(q_joint[j], axis).toRotationMatrix();
        r_[j] = Rjf * Rq;

        // 质心 = p_j + R_child · com
        c_[j] = p_[j] + r_[j] * to_vec3(J.com);
    }

    // ── 3. 子树质量矩：自下而上累加（表里父关节一定排在子关节前）────────
    for (int j = 0; j < kN; ++j)
    {
        m_[j] = arm_params::kJoints[j].mass;
        s_[j] = m_[j] * c_[j];
    }
    for (int j = kN - 1; j > 0; --j)
    {
        const int par = arm_params::kJoints[j].parent;
        if (par < 0)
            continue;
        m_[par] += m_[j];
        s_[par] += s_[j];
    }

    // ── 4. τ_i = (a_i × g) · (S_i − M_i · p_i) ────────────────────────
    const Eigen::Vector3d g = to_vec3(arm_params::kGravity);
    for (int j = 0; j < kN; ++j)
    {
        const Eigen::Vector3d d = s_[j] - m_[j] * p_[j];
        tau_joint[j] = a_[j].cross(g).dot(d);
    }

    // ── 5. 四连杆投影：从动件的重力矩折回驱动它的关节 ──────────────────
    //    q_dep = c · q_drv  ⇒  τ_drv += c · τ_dep
    tau_joint[arm_params::kMimicJoint] += arm_params::kMimicMult * tau_joint[arm_params::kMimicIndex];

    return true;
}

bool GravityComp::compute(const float q_motor[kMotor], float tau_motor[kMotor]) noexcept
{
    double q_joint[kN], tau_joint[kN];

    if (!solve(q_motor, q_joint, tau_joint))
    {
        for (int i = 0; i < kMotor; ++i)
            tau_motor[i] = 0.0f;
        return false;
    }

    for (int m = 0; m < kMotor; ++m)
    {
        // 关节侧 → 电机侧：J3 带传动 1.5:1，J2 轴反向（−1）
        double tau = tau_joint[arm_params::kMotorJoint[m]] * gain_ / arm_params::kTorqueScale[m];

        if (clamp_)
        {
            const double lim = arm_params::kTorqueLimit[m];
            if (tau >  lim) tau =  lim;
            if (tau < -lim) tau = -lim;
        }
        tau_motor[m] = static_cast<float>(tau);
    }
    return true;
}

void GravityComp::debug(const float q_motor[kMotor], double q_joint[7], double tau_joint[7],
                        double s[7], double m[7]) noexcept
{
    if (!solve(q_motor, q_joint, tau_joint))
    {
        for (int j = 0; j < kN; ++j)
        {
            q_joint[j] = 0.0;
            tau_joint[j] = 0.0;
        }
    }
    if (s)
        for (int j = 0; j < kN; ++j)
            s[j] = s_[j].norm();
    if (m)
        for (int j = 0; j < kN; ++j)
            m[j] = m_[j];
}

} // namespace arm
