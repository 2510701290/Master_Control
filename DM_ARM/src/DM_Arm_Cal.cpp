#include "DM_TimerNodes.hpp"
#include "Rtutil.hpp"
#include "GravityComp.hpp"

#include <atomic>
#include <chrono>
#include <utility>

#define JOINT_NUM 6

// ★ 先 0.3 上电确认方向/量级（P1），模型核对无误后改 1.0（P2）。
//   方向反了的表现：手一松，臂朝重力方向加速下坠。
//   模型/标定有问题时，宁可小增益，让它"变轻"而不是"变沉"。
static constexpr double kGravityGain = 0.3;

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

    static arm::GravityComp gravity;       // 无堆分配、无锁，构造完就再也不动内存
    gravity.set_gain(kGravityGain);

    std::array<float, JOINT_NUM> snap{};
    float tau[JOINT_NUM]{};

    while (running_.load(std::memory_order_acquire) && rclcpp::ok())
    {
        const uint8_t mask = g_arm.wait(snap);   // 阻塞，等某一台电机的新角度
        if (!running_.load())
            break;
        if (mask == 0)                            // 只是 stop() 唤醒
            continue;
        
        if (!gravity.compute(snap.data(), tau))// 角度里有 NaN/Inf
        {
            g_arm_torque.zero();
            continue;
        }
        else if(g_arm.Cal_En.load(std::memory_order_acquire)
             && g_arm.G_En.load(std::memory_order_acquire))
        {
            for (std::size_t i = 0; i < JOINT_NUM; ++i)
            {
                if(g_arm.Cal_ID_En[i])
                    g_arm_torque.set(i, tau[i]);
                else
                    g_arm_torque.set(i, 0);
            }
            
        }
        
    }

}
