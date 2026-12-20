#include "DM_Arm_Cal_Node.hpp"
#include "ArmState.hpp"
#include "Rtutil.hpp"
#include "GravityComp.hpp"
#include "DynamicsComp.hpp"

#include <atomic>
#include <chrono>
#include <utility>

// ★ 静态力（重力 g(q)）与动态力（惯性+科氏 M q̈ + C q̇）分开补偿，各自独立增益。
//   速度低通 / 加速度差分 / 死区 / 限幅 等滤波与估计逻辑已封装在 DynamicsComp 的运行时接口里，
//   这里只负责：读快照 → 算静态+动态 → 相加下发。
static constexpr double kGravityGain = 1.0;    // 重力补偿增益（静态）
static constexpr double kInertiaGain  = 0.0;  // 惯性项 M q̈ 增益：差分滞后会变负阻尼（自激），必须压低
static constexpr double kCoriolisGain = 0.2;   // 科氏/离心 C q̇ 增益：全补(1.0)猛推时会飙到 12 N·m 饱和反直觉，降到 0.4
static constexpr float  kDynTorqueClamp = 5.0f;// 动态力矩限幅 [N·m]，兜底防尖峰

DM_Arm_Cal_Node::DM_Arm_Cal_Node()
    : Node("DM_ArmState_Node")
{
    th_ = std::thread([this] { worker(); });
}

DM_Arm_Cal_Node::~DM_Arm_Cal_Node()
{
    running_.store(false);
    g_arm.stop();                          // ★唤醒卡在 wait() 里的线程
    if (th_.joinable())
        th_.join();
}

void DM_Arm_Cal_Node::worker()
{
    // pthread_setname_np(pthread_self(), "arm_cal");
    // thread_to_rt(30, 3);

    static arm::GravityComp grav;          // 静态：重力项 g(q)
    static arm::DynamicsComp dyn;          // 动态：惯性+科氏/离心 M q̈ + C q̇（本类不含重力）
    grav.set_gain(kGravityGain);
    dyn.set_inertia_gain(kInertiaGain);    // 惯性项压低：M q̈ 差分滞后自激的根源
    dyn.set_coriolis_gain(kCoriolisGain);  // 科氏/离心项可全补
    dyn.set_vel_filter(0.4f);              // 滤波/估计参数在 DynamicsComp 里调
    dyn.set_qdd_filter(0.3f);
    dyn.set_qdd_deadband(5.0f);
    dyn.set_qdd_clamp(150.0f);             // 急停真实加速度可达上百，限幅放宽
    dyn.set_vel_gate(0.03f, 0.05f);        // 速度自适应增益：低速动态增益趋 0，高速趋 1

    rtutil::PeriodicLoop tick(std::chrono::milliseconds(1));   // 固定 1kHz 节拍

    std::array<float, JOINT_NUM> pos{}, vel{};
    float tau_g[JOINT_NUM]{};
    float tau_d[JOINT_NUM]{};
    float tau[JOINT_NUM]{};
    auto t_prev = std::chrono::steady_clock::now();

    g_arm.Cal_ID_En[4].store(true, std::memory_order_release);
    g_arm.Cal_ID_En[3].store(true, std::memory_order_release);
    g_arm.Cal_ID_En[2].store(true, std::memory_order_release);
    g_arm.Cal_ID_En[1].store(true, std::memory_order_release);
    g_arm.Cal_ID_En[0].store(true, std::memory_order_release);

    int num = 0;
    uint32_t traj_seq_last = 0;

    while (running_.load(std::memory_order_acquire) && rclcpp::ok())
    {
        tick.wait_next();
        if (!running_.load())
            break;

        // 轨迹每次被重新设置（seq 变化），算一次目标速度
        const uint32_t traj_seq = g_arm_tar_pos.seq();
        if (traj_seq != traj_seq_last)
        {
            g_arm_tar_pos.compute_vel();
            traj_seq_last = traj_seq;
        }

        g_arm.snapshot_pos(pos);           // 非阻塞读全量位置快照
        g_arm.snapshot_vel(vel);           // 非阻塞读全量速度快照

        const auto t_now = std::chrono::steady_clock::now();
        const float dt = std::chrono::duration<float>(t_now - t_prev).count();
        t_prev = t_now;

        if (!grav.compute(pos.data(), tau_g))   // 静态：重力
        {
            g_arm_torque.zero();
            continue;
        }
        if (!dyn.compute(pos.data(), vel.data(), dt, tau_d))   // 动态：内部差分+滤波+RNEA
        {
            g_arm_torque.zero();
            continue;
        }
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
        {
            if (tau_d[i] >  kDynTorqueClamp) tau_d[i] =  kDynTorqueClamp;   // 动态力矩限幅
            if (tau_d[i] < -kDynTorqueClamp) tau_d[i] = -kDynTorqueClamp;
            tau[i] = tau_g[i] + tau_d[i];
        }

        if (g_arm.Cal_En.load(std::memory_order_acquire)
         && g_arm.G_En.load(std::memory_order_acquire))
        {
            for (std::size_t i = 0; i < JOINT_NUM; ++i)
            {
                if (g_arm.Cal_ID_En[i].load(std::memory_order_acquire))
                    g_arm_torque.set(i, tau[i]);
                else
                    g_arm_torque.set(i, 0.0f);
            }
            // g_arm_torque.set(0, 0);
            // g_arm_torque.set(1, 5);
            // g_arm_torque.set(2, tau[2]);
            // g_arm_torque.set(3, tau[3]);
            // g_arm_torque.set(4, tau[4]);
            // g_arm_torque.set(5, 0);
        }



        num++;
        if (num % 12000 == 0)
        {
            num = 0;
            std::fprintf(stderr, "[arm_cal] tau=%.3f %.3f %.3f %.3f %.3f %.3f\r\n"
                                 "  g(静态)=%.3f %.3f %.3f %.3f %.3f %.3f  d(动态)=%.3f %.3f %.3f %.3f %.3f %.3f\r\n"
                                 "  snap=%.3f %.3f %.3f %.3f %.3f %.3f  vel=%.3f %.3f %.3f %.3f %.3f %.3f\n",
                         tau[0], tau[1], tau[2], tau[3], tau[4], tau[5],
                         tau_g[0], tau_g[1], tau_g[2], tau_g[3], tau_g[4], tau_g[5],
                         tau_d[0], tau_d[1], tau_d[2], tau_d[3], tau_d[4], tau_d[5],
                         pos[0], pos[1], pos[2], pos[3], pos[4], pos[5],
                         vel[0], vel[1], vel[2], vel[3], vel[4], vel[5]);
        }
    }
}

