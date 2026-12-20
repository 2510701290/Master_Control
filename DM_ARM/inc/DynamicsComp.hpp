#ifndef DYNAMICS_COMP_HPP
#define DYNAMICS_COMP_HPP

// ═══════════════════════════════════════════════════════════════════════════
//  六轴机械臂动态项逆动力学（RNEA：递归牛顿-欧拉），1kHz 可用，无堆分配无锁。
//
//  只算动态项（惯性 + 科氏/离心）：
//      τ = M(q)·q̈ + C(q,q̇)·q̇
//  不含重力项——重力由 GravityComp 单独补偿，两者分开、各自独立增益。
//
//  做法：
//     forward 递推（根→叶）：算每个连杆的角速度 ω、角加速度 α、
//                            原点线加速度 v̇、质心线加速度 a_c（基座加速度 0）。
//     backward 递推（叶→根）：算质心力/力矩，累加子关节的力/力矩，
//        最后 τ_i = a_i · n_i。
//
//  四连杆：与 GravityComp 相同的 mimic 投影
//      q_3_1 = −q_2  ⇒  τ_2 ← τ_2 − τ_3_1
//
//  电机侧换算与 GravityComp 完全一致（kAngleScale/kTorqueScale）。
// ═══════════════════════════════════════════════════════════════════════════

#include <Eigen/Core>

#include <cstddef>

namespace arm {

class DynamicsComp
{
public:
    static constexpr int kMotor = 6;   // 电机数（对外）

    DynamicsComp() noexcept;

    // 每个控制周期调一次（1kHz）。
    //   q_motor[i]   : 关节侧角度 [rad]（g_arm 的 pos，已减零点/除传动比/取负）
    //   qd_motor[i]  : 关节侧角速度 [rad/s]
    //   qdd_motor[i] : 关节侧角加速度 [rad/s²]
    //   tau_motor[i] : 输出，电机侧补偿力矩 [N·m]（MIT 帧第 6 参）
    // 返回 false 表示输入非法（NaN/Inf），此时输出写成 0。
    bool compute(const float q_motor[kMotor],
                 const float qd_motor[kMotor],
                 const float qdd_motor[kMotor],
                 float tau_motor[kMotor]) noexcept;

    // 运行时接口：只传 q、qd 和 dt，内部做速度低通 → 差分估计加速度 → 死区/限幅/低通 → RNEA。
    // 把所有输入滤波、加速度估计都封装在这里，调用方只需喂原始 q/qd。
    bool compute(const float q_motor[kMotor],
                 const float qd_motor[kMotor],
                 float dt,
                 float tau_motor[kMotor]) noexcept;

    void   set_gain(double g) noexcept { gain_ = g; }
    double gain() const noexcept { return gain_; }
    void   set_clamp(bool on) noexcept { clamp_ = on; }

    // 惯性项 M(q)·q̈ 与 科氏/离心项 C(q,q̇)·q̇ 的独立增益（运行时接口用）。
    // 惯性项依赖"差分速度"估计加速度：量化噪声被放大 + 估计滞后会把前馈变成负阻尼（自激振荡），
    // 因此惯性增益要压低；科氏/离心项只依赖速度本身（无差分、能量中性），可给足甚至全补。
    void set_inertia_gain(double g)  noexcept { inertia_gain_  = g; }
    void set_coriolis_gain(double g) noexcept { coriolis_gain_ = g; }

    // 输入滤波 / 加速度估计参数（运行时接口用）
    void set_vel_filter(float a) noexcept   { vel_filter_ = a; }
    void set_qdd_filter(float a) noexcept   { qdd_filter_ = a; }
    void set_qdd_deadband(float d) noexcept { qdd_deadband_ = d; }
    void set_qdd_clamp(float c) noexcept    { qdd_clamp_ = c; }
    // 速度自适应增益：所有关节 |速度| 低于 enter 时动态增益为 0（静止/慢速压噪声），
    // 超过 exit 时为 1（运动/急停补惯性），中间线性过渡。无迟滞、无切换冲击。
    void set_vel_gate(float enter, float exit) noexcept { vel_gate_enter_ = enter; vel_gate_exit_ = exit; }

private:
    bool solve(const float q_motor[kMotor],
               const float qd_motor[kMotor],
               const float qdd_motor[kMotor],
               double tau_joint[7]) noexcept;

    // 关节力矩 → 电机力矩：乘增益、除扭矩 scale、限幅
    void project(const double tau_joint[7], double gain,
                 float tau_motor[kMotor]) const noexcept;

    double gain_  = 1.0;
    bool   clamp_ = true;

    // 惯性项 / 科氏项独立增益（运行时接口用；验证接口 compute(q,qd,qdd) 仍用 gain_ 全量）
    double inertia_gain_  = 1.0;
    double coriolis_gain_ = 1.0;

    // ── 输入滤波 / 加速度估计状态（运行时接口用）──
    static constexpr int kHistLen = 10;   // 环形缓冲长度（1kHz 下 = 10ms 差分窗口）

    float vel_filter_    = 0.2f;   // 速度一阶低通系数
    float qdd_filter_    = 0.3f;   // 加速度一阶低通系数
    float qdd_deadband_  = 5.0f;   // 加速度死区 [rad/s²]
    float qdd_clamp_     = 150.0f; // 加速度限幅 [rad/s²]（急停真实加速度可达上百）
    float vel_gate_enter_ = 0.03f; // 速度自适应增益：低于此动态增益为 0
    float vel_gate_exit_  = 0.08f; // 速度自适应增益：超过此动态增益为 1

    float vel_filt_[kMotor]{};             // 滤波后速度
    float qdd_[kMotor]{};                  // 滤波后加速度（低通状态）
    float vel_hist_[kMotor][kHistLen]{};   // 速度环形缓冲（差分窗口）
    int   hist_idx_ = 0;
    int   warmup_   = 0;                   // 缓冲预热计数

    Eigen::Matrix3d r_rpy_[7]{};   // 每关节固定旋转（父连杆系→关节系）

    // FK 中间量
    Eigen::Vector3d p_[7]{};   // 关节原点（世界系）
    Eigen::Matrix3d r_[7]{};   // 子连杆姿态（世界系）
    Eigen::Vector3d a_[7]{};   // 关节轴（世界系）
    Eigen::Vector3d c_[7]{};   // 子连杆质心（世界系）
    Eigen::Matrix3d I_[7]{};   // 质心系惯性张量（世界系，对称 3×3）

    // RNEA 中间量
    Eigen::Vector3d w_[7]{};   // 角速度 ω
    Eigen::Vector3d dw_[7]{};  // 角加速度 α
    Eigen::Vector3d v_[7]{};   // 关节原点线加速度
    Eigen::Vector3d ac_[7]{};  // 质心线加速度
    Eigen::Vector3d F_[7]{};   // 质心力
    Eigen::Vector3d N_[7]{};   // 质心力矩
    Eigen::Vector3d f_[7]{};   // 传播力
    Eigen::Vector3d n_[7]{};   // 传播力矩（关于关节原点）
};

} // namespace arm

#endif // DYNAMICS_COMP_HPP
