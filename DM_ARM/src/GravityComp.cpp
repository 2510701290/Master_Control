#include "GravityComp.hpp"
#include "ArmParams.hpp"

#include <cmath>

namespace arm {
namespace {

constexpr int kN = arm_params::kJoint;   // 7（6 受控 + 1 从动）

// ── 3×3 小工具（行主序，9 个 double 平铺，避免任何堆分配）──────────────
inline void mul33(const double A[9], const double B[9], double C[9]) noexcept
{
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            C[3 * i + j] = A[3 * i + 0] * B[0 + j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
}

inline void mulv(const double R[9], const double v[3], double out[3]) noexcept
{
    out[0] = R[0] * v[0] + R[1] * v[1] + R[2] * v[2];
    out[1] = R[3] * v[0] + R[4] * v[1] + R[5] * v[2];
    out[2] = R[6] * v[0] + R[7] * v[1] + R[8] * v[2];
}

// 罗德里格斯：绕单位轴 a 旋转 q（右手）
inline void rot_axis(const double a[3], double q, double R[9]) noexcept
{
    const double c = std::cos(q), s = std::sin(q), t = 1.0 - c;
    const double x = a[0], y = a[1], z = a[2];
    R[0] = t * x * x + c;     R[1] = t * x * y - s * z;  R[2] = t * x * z + s * y;
    R[3] = t * x * y + s * z; R[4] = t * y * y + c;      R[5] = t * y * z - s * x;
    R[6] = t * x * z - s * y; R[7] = t * y * z + s * x;  R[8] = t * z * z + c;
}

// URDF 的 rpy = 固定轴 XYZ 欧拉角：R = Rz(yaw) · Ry(pitch) · Rx(roll)
inline void rpy_to_mat(const double rpy[3], double R[9]) noexcept
{
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]);
    const double cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
    const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);

    R[0] = cy * cp; R[1] = cy * sp * sr - sy * cr; R[2] = cy * sp * cr + sy * sr;
    R[3] = sy * cp; R[4] = sy * sp * sr + cy * cr; R[5] = sy * sp * cr - cy * sr;
    R[6] = -sp;     R[7] = cp * sr;                R[8] = cp * cr;
}

} // namespace

GravityComp::GravityComp() noexcept
{
    static_assert(kN == 7, "ArmParams 的关节数变了，这里的三维数组长度也要跟着改");
    static_assert(arm_params::kMotor == 6, "电机数变了，接口的 6 也要跟着改");

    for (int j = 0; j < kN; ++j)
        rpy_to_mat(arm_params::kJoints[j].rpy, r_rpy_[j]);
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
    double t[3];
    for (int j = 0; j < kN; ++j)
    {
        const auto &J = arm_params::kJoints[j];
        const int par = J.parent;

        // 父连杆系的位姿；根关节挂在 base_link（世界系）上
        const double *Rp = (par < 0) ? nullptr : r_[par];
        const double *pp = (par < 0) ? nullptr : p_[par];

        // p_j = p_父 + R_父 · xyz
        if (Rp) mulv(Rp, J.xyz, t); else { t[0] = J.xyz[0]; t[1] = J.xyz[1]; t[2] = J.xyz[2]; }
        for (int k = 0; k < 3; ++k)
            p_[j][k] = (pp ? pp[k] : 0.0) + t[k];

        // R_jointframe = R_父 · R_rpy
        double Rjf[9];
        if (Rp) mul33(Rp, r_rpy_[j], Rjf);
        else    for (int k = 0; k < 9; ++k) Rjf[k] = r_rpy_[j][k];

        // 轴在世界系里的方向（绕自身轴转，方向不变）
        mulv(Rjf, J.axis, a_[j]);

        // 子连杆姿态 = R_jointframe · Rot(axis, q_j)
        double Rq[9];
        rot_axis(J.axis, q_joint[j], Rq);
        mul33(Rjf, Rq, r_[j]);

        // 质心 = p_j + R_child · com
        mulv(r_[j], J.com, t);
        for (int k = 0; k < 3; ++k)
            c_[j][k] = p_[j][k] + t[k];
    }

    // ── 3. 子树质量矩：自下而上累加（表里父关节一定排在子关节前）────────
    for (int j = 0; j < kN; ++j)
    {
        const double mj = arm_params::kJoints[j].mass;
        m_[j] = mj;
        for (int k = 0; k < 3; ++k)
            s_[j][k] = mj * c_[j][k];
    }
    for (int j = kN - 1; j > 0; --j)
    {
        const int par = arm_params::kJoints[j].parent;
        if (par < 0)
            continue;
        m_[par] += m_[j];
        for (int k = 0; k < 3; ++k)
            s_[par][k] += s_[j][k];
    }

    // ── 4. τ_i = (a_i × g) · (S_i − M_i · p_i) ────────────────────────
    const double gx = arm_params::kGravity[0];
    const double gy = arm_params::kGravity[1];
    const double gz = arm_params::kGravity[2];

    for (int j = 0; j < kN; ++j)
    {
        const double ax = a_[j][0], ay = a_[j][1], az = a_[j][2];
        // a × g
        const double cx = ay * gz - az * gy;
        const double cy = az * gx - ax * gz;
        const double cz = ax * gy - ay * gx;

        const double dx = s_[j][0] - m_[j] * p_[j][0];
        const double dy = s_[j][1] - m_[j] * p_[j][1];
        const double dz = s_[j][2] - m_[j] * p_[j][2];

        tau_joint[j] = cx * dx + cy * dy + cz * dz;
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
            s[j] = std::sqrt(s_[j][0] * s_[j][0] + s_[j][1] * s_[j][1] + s_[j][2] * s_[j][2]);
    if (m)
        for (int j = 0; j < kN; ++j)
            m[j] = m_[j];
}

} // namespace arm
