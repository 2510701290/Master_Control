#include "DM_TimerNodes.hpp"
#include "Rtutil.hpp"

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
    // 命名 + timerslack + 锁内存 + 调度策略/绑核（都在 Rtutil 里）
    rtutil::setup_rt_thread("dm_tx_6k",
                            40'000, 333'333,     // DL 预算（本机回退 FIFO，见 Rtutil 注释）
                            /*fifo_prio=*/40, /*cpu=*/2);

    // 6 kHz 节拍：166.666 us 一拍，提前 60 us 唤醒 + 自旋对齐
    rtutil::PeriodicLoop tick(std::chrono::nanoseconds(166'666),
                              std::chrono::microseconds(60),
                              &g_tx_skip);

    std::size_t i = 0;

    while (running_.load(std::memory_order_acquire))
    {
        tick.wait_next();
        if (dms_[i] && dms_[i]->DM_FD_MIT(0.f, 0.f, 0.f, 0.f,
                                          g_arm_torque.get(i)) != DM_OK)
            fail_cnt_[i].fetch_add(1, std::memory_order_relaxed);

        if (++i >= dms_.size())
            i = 0;
    }
}
