#include "DynamicsComp.hpp"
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

// {Ixx, Ixy, Ixz, Iyy, Iyz, Izz} → 对称 3×3 矩阵
inline Eigen::Matrix3d inertia_to_mat(const double I[6]) noexcept
{
    Eigen::Matrix3d M;
    M << I[0], I[1], I[2],
         I[1], I[3], I[4],
         I[2], I[4], I[5];
    return M;
}

} // namespace

DynamicsComp::DynamicsComp() noexcept
{
    static_assert(kN == 7, "ArmParams 的关节数变了，这里的三维数组长度也要跟着改");
    static_assert(arm_params::kMotor == 6, "电机数变了，接口的 6 也要跟着改");

    for (int j = 0; j < kN; ++j)
        r_rpy_[j] = rpy_to_mat(arm_params::kJoints[j].rpy);
}

bool DynamicsComp::solve(const float q_motor[kMotor],
                         const float qd_motor[kMotor],
                         const float qdd_motor[kMotor],
                         double tau_joint[7]) noexcept
{
    double q_joint[kN], qd_joint[kN], qdd_joint[kN];

    // ── 1. 电机侧 → 模型侧 ─────────────────────────────────────────────
    // 角度带 offset，速度/加速度只乘 scale（offset 是常数，导数为 0）。
    for (int m = 0; m < kMotor; ++m)
    {
        const int j = arm_params::kMotorJoint[m];
        const double s = arm_params::kAngleScale[m];
        q_joint[j]   = s * q_motor[m] + arm_params::kAngleOffset[m];
        qd_joint[j]  = s * qd_motor[m];
        qdd_joint[j] = s * qdd_motor[m];
        if (!std::isfinite(q_joint[j]) || !std::isfinite(qd_joint[j]) || !std::isfinite(qdd_joint[j]))
            return false;
    }
    // 四连杆从动件：q_3_1 = −q_2（mimic），速度/加速度同关系
    q_joint[arm_params::kMimicIndex]   = arm_params::kMimicMult * q_joint[arm_params::kMimicJoint];
    qd_joint[arm_params::kMimicIndex]  = arm_params::kMimicMult * qd_joint[arm_params::kMimicJoint];
    qdd_joint[arm_params::kMimicIndex] = arm_params::kMimicMult * qdd_joint[arm_params::kMimicJoint];

    // ── 2. 正运动学：p / r / a / c / I ─────────────────────────────────
    for (int j = 0; j < kN; ++j)
    {
        const auto &J = arm_params::kJoints[j];
        const int par = J.parent;

        const Eigen::Matrix3d *Rp = (par < 0) ? nullptr : &r_[par];
        const Eigen::Vector3d *pp = (par < 0) ? nullptr : &p_[par];

        const Eigen::Vector3d xyz = to_vec3(J.xyz);
        p_[j] = (pp ? *pp : Eigen::Vector3d::Zero())
              + (Rp ? (*Rp * xyz) : xyz);

        const Eigen::Matrix3d Rjf = Rp ? (*Rp * r_rpy_[j]) : r_rpy_[j];

        const Eigen::Vector3d axis = to_vec3(J.axis);
        a_[j] = Rjf * axis;

        const Eigen::Matrix3d Rq =
            Eigen::AngleAxisd(q_joint[j], axis).toRotationMatrix();
        r_[j] = Rjf * Rq;

        c_[j] = p_[j] + r_[j] * to_vec3(J.com);

        // 惯性张量：连杆系 → 世界系（I_link 关于质心）
        I_[j] = r_[j] * inertia_to_mat(J.I) * r_[j].transpose();
    }

    // ── 3. forward 递推：ω / α / v̇ / a_c ──────────────────────────────
    // 纯动态项（惯性 + 科氏/离心），不含重力：基座加速度取 0；
    // 重力由 GravityComp 单独补偿，不在本类里重复计算。
    const Eigen::Vector3d v_base = Eigen::Vector3d::Zero();

    for (int j = 0; j < kN; ++j)
    {
        const int par = arm_params::kJoints[j].parent;
        const Eigen::Vector3d *wp  = (par < 0) ? nullptr : &w_[par];
        const Eigen::Vector3d *dwp = (par < 0) ? nullptr : &dw_[par];
        const Eigen::Vector3d *vp  = (par < 0) ? nullptr : &v_[par];

        const double qd  = qd_joint[j];
        const double qdd = qdd_joint[j];
        const Eigen::Vector3d &ax = a_[j];

        // ω_j = ω_par + a_j·q̇
        w_[j] = (wp ? *wp : Eigen::Vector3d::Zero()) + ax * qd;

        // α_j = α_par + a_j·q̈ + ω_par × (a_j·q̇)
        const Eigen::Vector3d aqd = ax * qd;
        const Eigen::Vector3d wpaqd = wp ? wp->cross(aqd) : Eigen::Vector3d::Zero();
        dw_[j] = (dwp ? *dwp : Eigen::Vector3d::Zero()) + ax * qdd + wpaqd;

        // r_vec = p_j − p_par（固定在父连杆上的向量）
        const Eigen::Vector3d rvec =
            p_[j] - (par < 0 ? Eigen::Vector3d::Zero() : p_[par]);

        // v̇_j = v̇_par + ω̇_par × r_vec + ω_par × (ω_par × r_vec)   ← 用父连杆的 ω/ω̇
        Eigen::Vector3d vdot = vp ? *vp : v_base;
        if (par >= 0)
        {
            const Eigen::Vector3d wxr = wp->cross(rvec);
            vdot += dwp->cross(rvec) + wp->cross(wxr);
        }
        v_[j] = vdot;

        // a_c,j = v̇_j + α_j × c_rel + ω_j × (ω_j × c_rel)，c_rel = c_j − p_j
        const Eigen::Vector3d crel = c_[j] - p_[j];
        const Eigen::Vector3d wxc = w_[j].cross(crel);
        ac_[j] = v_[j] + dw_[j].cross(crel) + w_[j].cross(wxc);
    }

    // ── 4. backward 递推：F / N / f / n / τ ────────────────────────────
    for (int j = 0; j < kN; ++j)
    {
        const double mj = arm_params::kJoints[j].mass;

        F_[j] = mj * ac_[j];
        N_[j] = I_[j] * dw_[j] + w_[j].cross(I_[j] * w_[j]);

        // 初始 f = F，n = N + c_rel × F，c_rel = c_j − p_j
        const Eigen::Vector3d crel = c_[j] - p_[j];
        f_[j] = F_[j];
        n_[j] = N_[j] + crel.cross(F_[j]);
    }

    // 从叶到根累加子关节的力/力矩
    for (int j = kN - 1; j > 0; --j)
    {
        const int par = arm_params::kJoints[j].parent;
        if (par < 0)
            continue;

        const Eigen::Vector3d rvec = p_[j] - p_[par];
        f_[par] += f_[j];
        n_[par] += n_[j] + rvec.cross(f_[j]);
    }

    for (int j = 0; j < kN; ++j)
        tau_joint[j] = a_[j].dot(n_[j]);

    // 四连杆投影：τ_drv += c · τ_dep
    tau_joint[arm_params::kMimicJoint] += arm_params::kMimicMult * tau_joint[arm_params::kMimicIndex];

    return true;
}

void DynamicsComp::project(const double tau_joint[7], double gain,
                           float tau_motor[kMotor]) const noexcept
{
    for (int m = 0; m < kMotor; ++m)
    {
        double tau = tau_joint[arm_params::kMotorJoint[m]] * gain / arm_params::kTorqueScale[m];

        if (clamp_)
        {
            const double lim = arm_params::kTorqueLimit[m];
            if (tau >  lim) tau =  lim;
            if (tau < -lim) tau = -lim;
        }
        tau_motor[m] = static_cast<float>(tau);
    }
}

bool DynamicsComp::compute(const float q_motor[kMotor],
                           const float qd_motor[kMotor],
                           const float qdd_motor[kMotor],
                           float tau_motor[kMotor]) noexcept
{
    double tau_joint[kN];

    if (!solve(q_motor, qd_motor, qdd_motor, tau_joint))
    {
        for (int i = 0; i < kMotor; ++i)
            tau_motor[i] = 0.0f;
        return false;
    }

    project(tau_joint, gain_, tau_motor);
    return true;
}

bool DynamicsComp::compute(const float q_motor[kMotor],
                           const float qd_motor[kMotor],
                           float dt, float tau_motor[kMotor]) noexcept
{
    // 1. 速度低通（12 位量化噪声从源头压） + 写环形缓冲
    for (int i = 0; i < kMotor; ++i)
    {
        vel_filt_[i] = vel_filter_ * qd_motor[i] + (1.0f - vel_filter_) * vel_filt_[i];
        vel_hist_[i][hist_idx_] = vel_filt_[i];
    }

    // 2. 速度自适应增益（平滑过渡，无迟滞）：低速趋 0 压噪声，高速趋 1 补惯性
    float max_speed = 0.0f;
    for (int i = 0; i < kMotor; ++i)
    {
        const float s = std::fabs(vel_filt_[i]);
        if (s > max_speed) max_speed = s;
    }
    float gate;
    if (max_speed <= vel_gate_enter_)          gate = 0.0f;
    else if (max_speed >= vel_gate_exit_)      gate = 1.0f;
    else gate = (max_speed - vel_gate_enter_) / (vel_gate_exit_ - vel_gate_enter_);

    // 3. 长窗口差分估计加速度 + 死区 + 限幅 + 低通
    float qdd[kMotor];
    if (warmup_ < kHistLen)
    {
        ++warmup_;                             // 缓冲未满，不差分
        for (int i = 0; i < kMotor; ++i)
            qdd[i] = 0.0f;
    }
    else
    {
        const int   oldest = (hist_idx_ + 1) % kHistLen;
        const float win = (dt > 1e-4f && dt < 0.05f) ? dt * kHistLen : 0.010f;
        for (int i = 0; i < kMotor; ++i)
        {
            float a = (vel_filt_[i] - vel_hist_[i][oldest]) / win;
            if (a > -qdd_deadband_ && a < qdd_deadband_) a = 0.0f;
            if (a >  qdd_clamp_) a =  qdd_clamp_;
            if (a < -qdd_clamp_) a = -qdd_clamp_;
            qdd_[i] = qdd_filter_ * a + (1.0f - qdd_filter_) * qdd_[i];
            qdd[i]  = qdd_[i];
        }
    }
    hist_idx_ = (hist_idx_ + 1) % kHistLen;

    // 4. 拆分动态项：
    //    τ_M = M(q)·q̈（惯性，用估计加速度）—— 差分滞后/量化噪声的来源，低增益
    //    τ_C = C(q,q̇)·q̇（科氏/离心，用滤波速度）—— 只依赖速度、无差分、能量中性，可全补
    double tau_M[kN], tau_C[kN];
    const float qd_zero[kMotor]  = {0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
    const float qdd_zero[kMotor] = {0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
    float tau_inertia[kMotor], tau_coriolis[kMotor];

    if (!solve(q_motor, qd_zero,  qdd,     tau_M) ||
        !solve(q_motor, vel_filt_, qdd_zero, tau_C))
    {
        for (int i = 0; i < kMotor; ++i)
            tau_motor[i] = 0.0f;
        return false;
    }

    project(tau_M, inertia_gain_,  tau_inertia);
    project(tau_C, coriolis_gain_, tau_coriolis);

    // 5. 合成并应用速度自适应增益：低速时动态补偿按 gate 衰减，压掉量化噪声
    for (int i = 0; i < kMotor; ++i)
        tau_motor[i] = (tau_inertia[i] + tau_coriolis[i]) * gate;

    return true;
}

} // namespace arm
