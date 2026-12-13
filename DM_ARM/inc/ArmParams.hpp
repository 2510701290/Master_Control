#ifndef ARM_PARAMS_HPP
#define ARM_PARAMS_HPP
// ═══════════════════════════════════════════════════════════════════════════
//  自动生成，请勿手改。
//  生成器：DM_ARM/tools/gen_arm_params.py
//  来源  ：robot_with_inertial.urdf
//
//  关节顺序 = 树的广度优先序（父关节一定排在子关节前），
//  从动关节（mimic）按树的顺序插在中间，靠 kMotorJoint 把电机下标映射过去。
//  每个关节的参数都挂在它驱动的子连杆上（URDF 的 <inertial> 就在子连杆里）。
// ═══════════════════════════════════════════════════════════════════════════

namespace arm_params {

inline constexpr int kJoint = 7;   // 模型关节数（6 受控 + 1 从动）
inline constexpr int kMotor = 6;   // 受控电机数

struct Joint
{
    const char* name;   // URDF 里的关节名
    int         parent; // 父关节下标，-1 = 挂在 base_link 上
    double      xyz[3]; // 父连杆系 → 关节系（平移）
    double      rpy[3]; // 父连杆系 → 关节系（固定轴 xyz，弧度）
    double      axis[3];// 关节轴（关节系内，已单位化）
    double      mass;   // 子连杆质量 [kg]
    double      com[3]; // 子连杆系内质心 [m]
    double      I[6];   // 质心系惯性张量 {Ixx,Ixy,Ixz,Iyy,Iyz,Izz} [kg·m²]，连杆系表达
};

inline constexpr Joint kJoints[kJoint] = {
    {
        /* Joint_1    */ "Joint_1", -1,
        {0.03, 0.038, -0.004}, {0, 0, -1.57079633},
        {0, 0, 1},
        1.75575, {-0.00379776, 0.0467497, 0.0481604}, {0.00399059, -0.000299867, 0.00011949, 0.00179366, -0.000160293, 0.00495147},
    },
    {
        /* Joint_2    */ "Joint_2", 0,
        {0, 0.08125, 0.05}, {-1.57079633, -0.34909265, 3.14159265},
        {0, 0, 1},
        1.2680286165, {0.308453, -0.000249324, -0.0100994}, {0.0008153376843, 1.2253204443e-05, 0.001836045999, 0.014886297468, 1.3439146599e-05, 0.014409030456},
    },
    {
        /* Joint_3    */ "Joint_3", 1,
        {0.36, 9.65e-06, -0.0244142}, {0, 0, -1.3265},
        {0, 0, 1},
        1.63826, {0.0155714, -0.100375, 0.108253}, {0.0112029, -0.000562276, 2.86053e-05, 0.0037511, 0.000550511, 0.0118201},
    },
    {
        /* Joint_3_1  */ "Joint_3_1", 1,
        {0.36, 9.65e-06, -0.0244142}, {0, 0, -1.22170366},
        {0, 0, 1},
        0.105696, {0.0644031, 0.0509651, -0.0379031}, {0.000353995, -4.70723e-05, 0.000111072, 0.000388108, 5.27202e-05, 0.00014519},
    },
    {
        /* Joint_4    */ "Joint_4", 2,
        {1.642e-05, -0.21449998, 0.1056642}, {1.5708, 0, 7.658e-05},
        {0, 0, 1},
        0.628995, {-3.28414e-05, -0.00876936, 0.0935853}, {0.0026152, -5.74498e-06, 3.45962e-06, 0.00169972, 0.000715619, 0.00120698},
    },
    {
        /* Joint_5    */ "Joint_5", 4,
        {-0.00025657, -0.04899879, 0.1475002}, {1.5708, 0, 0},
        {0, 0, 1},
        0.488214, {0.00011146, -0.0049224, -0.0500235}, {0.000293594, -6.06569e-07, 2.24729e-06, 0.000265442, 1.82265e-06, 0.00019702},
    },
    {
        /* Joint_6    */ "Joint_6", 5,
        {0.00025658, 0.00499964, -0.04899937}, {-1.5708, 0, 1e-08},
        {0, 0, 1},
        0.95, {6.93818e-05, 1.96893e-07, 0.0402867}, {0.00122608, -4.08973e-05, 1.47023e-06, 0.000594011, -1.00551e-07, 0.000899614},
    },
};

// 四连杆从动关节：q[mimic_index] = mimic_mult * q[mimic_joint] + mimic_offset
inline constexpr int    kMimicIndex  = 3;   // 模型下标 3 = Joint_3_1
inline constexpr int    kMimicJoint  = 1;   // Joint_2
inline constexpr double kMimicMult   = -1;
inline constexpr double kMimicOffset = 0;

// 电机侧 ↔ 模型侧，两组换算互不相干：
//   角度：q_joint   = kAngleScale * q_motor + kAngleOffset
//   力矩：tau_motor = tau_joint / kTorqueScale
// kAngleScale 只做符号（g_arm 存的是关节侧角度，回调里已减零点、已除 1.5）；
// kAngleOffset 是台大 DH 零位换算到 CAD 零位的固定偏置（q_motor = 0 时 q_urdf 的值）。
// kTorqueScale 是传动比：J3 = 1.5；J2/J4 = -1、J5 = -1 是轴反向。
// 取负位置决定同号与否：main.cpp 取负（J2/J4）→ angle/torque 异号；scale 表取负（J5）→ 同号。
inline constexpr int    kMotorJoint[kMotor] = {0, 1, 2, 4, 5, 6};

inline constexpr double kAngleScale[kMotor]  = {1, 1, 1, 1, -1, 1};
inline constexpr double kAngleOffset[kMotor] = {0, -2.79253, 1.32645, 0, 0, 0};

inline constexpr double kTorqueScale[kMotor] = {1, -1, 1.5, -1, -1, 1};
inline constexpr double kTorqueLimit[kMotor] = {28.0, 120.0, 28.0, 10.0, 10.0, 10.0};

// 世界重力（z 向下）
inline constexpr double kGravity[3] = {0.0, 0.0, -9.81};

// 受控链总质量（不含 base_link）：6.835 kg
inline constexpr double kMassTotal = 6.8349436165;

} // namespace arm_params

#endif // ARM_PARAMS_HPP
