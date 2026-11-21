#include "DM_TimerNodes.hpp"
#include "Rtutil.hpp"

#include <pthread.h>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <thread>

DM_Watch_Dog_TimerNode::DM_Watch_Dog_TimerNode(const DmArray &dms)
    : Node("DM_Watch_Dog_TimerNode"), dms_(dms)
{
    th_ = std::thread([this] { loop(); });
}

DM_Watch_Dog_TimerNode::~DM_Watch_Dog_TimerNode()
{
    running_.store(false);
    if (th_.joinable())
        th_.join();
}

void DM_Watch_Dog_TimerNode::loop()
{
    // pthread_setname_np(pthread_self(), "dm_wdog");
    // thread_to_rt(10, 2);

    constexpr auto period = std::chrono::milliseconds(200);

    auto next = std::chrono::steady_clock::now();

    while (running_.load(std::memory_order_acquire))
    {
        next += period;
        std::this_thread::sleep_until(next);

        bool all_ok = true;

        for (const auto &dm : dms_)
        {
            if (!dm)
            {
                all_ok = false;
                continue;
            }

            if (dm->watch_dog() == DM_ERROR)   // 喂狗超时 → 通讯丢失
                all_ok = false;

            if (dm->ERR != 1)                  // 0 = 未使能；其它 = 故障码
                all_ok = false;
        }

        // 只在"全部正常"状态翻转时动作
        if (all_ok == cal_en_last_)
            continue;

        cal_en_last_ = all_ok;

        if (all_ok)
        {
            g_arm.Cal_En.store(true, std::memory_order_release);
            RCLCPP_INFO(get_logger(), "机械臂通讯正常 → 重力补偿使能");
        }
        else
        {
            g_arm.Cal_En.store(false, std::memory_order_release);
            g_arm_torque.zero();

            // ★ 定位到具体哪台、什么原因：
            //   dog 到 5/5 → 连续 1 秒没收到反馈帧（丢帧/断线）
            //   dog < 5 但 ERR != 1 → 帧在来，但电机自己报了错/掉使能
            char detail[256];
            int  n = 0;
            detail[0] = '\0';
            for (std::size_t k = 0; k < dms_.size(); ++k)
            {
                const auto &dm = dms_[k];
                if (!dm)
                {
                    n += std::snprintf(detail + n, sizeof(detail) - n, "dm%zu(null) ", k + 1);
                    continue;
                }
                if (dm->ERR == 1 && dm->watch_dog_cnt < dm->watch_dog_timeout)
                    continue;   // 这台正常，不打
                n += std::snprintf(detail + n, sizeof(detail) - n,
                                   "dm%zu(ERR=%d,dog=%u/%u) ",
                                   k + 1, dm->ERR,
                                   dm->watch_dog_cnt, dm->watch_dog_timeout);
                if (n >= static_cast<int>(sizeof(detail)) - 48)
                    break;      // 缓冲区快满，别越界
            }
            RCLCPP_WARN(get_logger(), "有电机异常 → 停止计算并清零力矩 | %s", detail);
        }
    }
}
