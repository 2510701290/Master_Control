#include "DM_TimerNodes.hpp"
#include "Rtutil.hpp"

#include <pthread.h>
#include <atomic>
#include <chrono>
#include <thread>

DM_Send_TimerNode::DM_Send_TimerNode(const DmArray &dms)
    : Node("DM_Send_TimerNode"), dms_(dms)
{
    for (auto &c : fail_cnt_) c.store(0, std::memory_order_relaxed);
    th_ = std::thread([this] { sender_loop(); });
}

DM_Send_TimerNode::~DM_Send_TimerNode()
{
    running_.store(false);
    if (th_.joinable())
        th_.join();
}

void DM_Send_TimerNode::sender_loop()
{
    pthread_setname_np(pthread_self(), "dm_tx_6k");
    thread_to_rt(40, 2);

    constexpr auto period = std::chrono::nanoseconds(166'667);

    auto next = std::chrono::steady_clock::now();
    std::size_t i = 0;

    while (running_.load(std::memory_order_acquire))
    {
        next += period;
        std::this_thread::sleep_until(next);

        // 落后超过一个周期就放弃追赶，直接对齐到当前时刻
        // （否则 sleep_until 会连续返回，等于补发突发，正是要避免的）
        const auto now = std::chrono::steady_clock::now();
        if (now - next > period)
        {
            g_tx_skip.fetch_add(1, std::memory_order_relaxed);   // 只记次数
            next = now;
        }

        if (dms_[i] && dms_[i]->DM_FD_MIT(0.0f, 0.0f, 0.0f, 0.0f,
                                          g_arm_torque.get(i)) != DM_OK)
        {
            fail_cnt_[i].fetch_add(1, std::memory_order_relaxed);
        }

        if (++i >= dms_.size())
            i = 0;
    }
}
