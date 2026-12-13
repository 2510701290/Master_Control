#include "DynamicsComp.hpp"
#include "ArmParams.hpp"

#include <cmath>

namespace arm {
namespace {

constexpr int kN = arm_params::kJoint;   // 7（6 受控 + 1 从动）

// ── 3×3 行主序工具（9 个 double 平铺，无堆分配）──────────────────────────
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

inline void cross(const double a[3], const double b[3], double out[3]) noexcept
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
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

// 连杆系惯性张量 → 世界系：I_world = R · I_link · Rᵀ
inline void rotate_inertia(const double R[9], const double Il[9], double Iw[9]) noexcept
{
    double tmp[9];
    mul33(R, Il, tmp);
    const double Rt[9] = {R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]};
    mul33(tmp, Rt, Iw);
}

} // namespace

DynamicsComp::DynamicsComp() noexcept
{
    static_assert(kN == 7, "ArmParams 的关节数变了，这里的三维数组长度也要跟着改");
    static_assert(arm_params::kMotor == 6, "电机数变了，接口的 6 也要跟着改");

    for (int j = 0; j < kN; ++j)
        rpy_to_mat(arm_params::kJoints[j].rpy, r_rpy_[j]);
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
    double t[3];
    for (int j = 0; j < kN; ++j)
    {
        const auto &J = arm_params::kJoints[j];
        const int par = J.parent;

        const double *Rp = (par < 0) ? nullptr : r_[par];
        const double *pp = (par < 0) ? nullptr : p_[par];

        if (Rp) mulv(Rp, J.xyz, t); else { t[0] = J.xyz[0]; t[1] = J.xyz[1]; t[2] = J.xyz[2]; }
        for (int k = 0; k < 3; ++k)
            p_[j][k] = (pp ? pp[k] : 0.0) + t[k];

        double Rjf[9];
        if (Rp) mul33(Rp, r_rpy_[j], Rjf);
        else    for (int k = 0; k < 9; ++k) Rjf[k] = r_rpy_[j][k];

        mulv(Rjf, J.axis, a_[j]);

        double Rq[9];
        rot_axis(J.axis, q_joint[j], Rq);
        mul33(Rjf, Rq, r_[j]);

        mulv(r_[j], J.com, t);
        for (int k = 0; k < 3; ++k)
            c_[j][k] = p_[j][k] + t[k];

        // 惯性张量：连杆系 → 世界系（I_link 关于质心）
        const double Il[9] = {
            J.I[0], J.I[1], J.I[2],
            J.I[1], J.I[3], J.I[4],
            J.I[2], J.I[4], J.I[5],
        };
        rotate_inertia(r_[j], Il, I_[j]);
    }

    // ── 3. forward 递推：ω / α / v̇ / a_c ──────────────────────────────
    // 纯动态项（惯性 + 科氏/离心），不含重力：基座加速度取 0；
    // 重力由 GravityComp 单独补偿，不在本类里重复计算。
    const double v_base[3] = {0.0, 0.0, 0.0};

    for (int j = 0; j < kN; ++j)
    {
        const int par = arm_params::kJoints[j].parent;
        const double *wp  = (par < 0) ? nullptr : w_[par];
        const double *dwp = (par < 0) ? nullptr : dw_[par];
        const double *vp  = (par < 0) ? nullptr : v_[par];

        const double qd  = qd_joint[j];
        const double qdd = qdd_joint[j];
        const double *ax = a_[j];

        // ω_j = ω_par + a_j·q̇
        for (int k = 0; k < 3; ++k)
            w_[j][k] = (wp ? wp[k] : 0.0) + ax[k] * qd;

        // α_j = α_par + a_j·q̈ + ω_par × (a_j·q̇)
        double aqd[3] = {ax[0] * qd, ax[1] * qd, ax[2] * qd};
        double wpaqd[3] = {0, 0, 0};
        if (wp) cross(wp, aqd, wpaqd);
        for (int k = 0; k < 3; ++k)
            dw_[j][k] = (dwp ? dwp[k] : 0.0) + ax[k] * qdd + wpaqd[k];

        // r_vec = p_j − p_par（固定在父连杆上的向量）
        double rvec[3];
        for (int k = 0; k < 3; ++k)
            rvec[k] = p_[j][k] - (par < 0 ? 0.0 : p_[par][k]);

        // v̇_j = v̇_par + ω̇_par × r_vec + ω_par × (ω_par × r_vec)   ← 用父连杆的 ω/ω̇
        double dwxr[3], wxr[3], wxwxr[3];
        if (par < 0)
        {
            dwxr[0] = dwxr[1] = dwxr[2] = 0.0;
            wxwxr[0] = wxwxr[1] = wxwxr[2] = 0.0;
        }
        else
        {
            cross(dwp, rvec, dwxr);
            cross(wp, rvec, wxr);
            cross(wp, wxr, wxwxr);
        }
        for (int k = 0; k < 3; ++k)
            v_[j][k] = (vp ? vp[k] : v_base[k]) + dwxr[k] + wxwxr[k];

        // a_c,j = v̇_j + α_j × c_rel + ω_j × (ω_j × c_rel)，c_rel = c_j − p_j
        double crel[3] = {c_[j][0] - p_[j][0], c_[j][1] - p_[j][1], c_[j][2] - p_[j][2]};
        double dwxc[3], wxc[3], wxwxc[3];
        cross(dw_[j], crel, dwxc);
        cross(w_[j], crel, wxc);
        cross(w_[j], wxc, wxwxc);
        for (int k = 0; k < 3; ++k)
            ac_[j][k] = v_[j][k] + dwxc[k] + wxwxc[k];
    }

    // ── 4. backward 递推：F / N / f / n / τ ────────────────────────────
    for (int j = 0; j < kN; ++j)
    {
        const double mj = arm_params::kJoints[j].mass;

        for (int k = 0; k < 3; ++k)
            F_[j][k] = mj * ac_[j][k];

        double Iw[3], Idw[3], wIw[3];
        mulv(I_[j], w_[j], Iw);
        cross(w_[j], Iw, wIw);
        mulv(I_[j], dw_[j], Idw);
        for (int k = 0; k < 3; ++k)
            N_[j][k] = Idw[k] + wIw[k];

        // 初始 f = F，n = N + c_rel × F，c_rel = c_j − p_j
        double crel[3] = {c_[j][0] - p_[j][0], c_[j][1] - p_[j][1], c_[j][2] - p_[j][2]};
        double cF[3];
        cross(crel, F_[j], cF);
        for (int k = 0; k < 3; ++k)
        {
            f_[j][k] = F_[j][k];
            n_[j][k] = N_[j][k] + cF[k];
        }
    }

    // 从叶到根累加子关节的力/力矩
    for (int j = kN - 1; j > 0; --j)
    {
        const int par = arm_params::kJoints[j].parent;
        if (par < 0)
            continue;

        double rvec[3], rxf[3];
        for (int k = 0; k < 3; ++k)
            rvec[k] = p_[j][k] - p_[par][k];
        cross(rvec, f_[j], rxf);

        for (int k = 0; k < 3; ++k)
        {
            f_[par][k] += f_[j][k];
            n_[par][k] += n_[j][k] + rxf[k];
        }
    }

    for (int j = 0; j < kN; ++j)
        tau_joint[j] = a_[j][0] * n_[j][0] + a_[j][1] * n_[j][1] + a_[j][2] * n_[j][2];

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
