#include "DM_TimerNodes.hpp"
#include "Rtutil.hpp"

#include <atomic>
#include <chrono>
#include <utility>

#define JOINT_NUM 6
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
    std::array<float, JOINT_NUM> snap{};

    while (running_.load(std::memory_order_acquire) && rclcpp::ok())
    {
        const uint8_t mask = g_arm.wait(snap);   // 阻塞，等 EN_Motor 变非 0
        if (!running_.load())
            break;
        if (mask == 0)                            // 只是 stop() 唤醒
            continue;

        // 在这里进行1kHz的重补计算
        g_arm.set(0, 0.0f);
        g_arm.set(1, 0.0f);
        g_arm.set(2, 0.0f);
        g_arm.set(3, 0.0f);
        g_arm.set(4, 0.0f);
        g_arm.set(5, 0.0f);
        
    }
}