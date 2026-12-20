#include "DM_Start_TimerNode.hpp"
#include "ArmState.hpp"
#include "Rtutil.hpp"

#include <pthread.h>
#include <atomic>
#include <chrono>
#include <thread>

DM_Start_TimerNode::DM_Start_TimerNode(const DmArray &dms)
    : Node("DM_Start_TimerNode"), dms_(dms)
{
    th_ = std::thread([this] { loop(); });
}

DM_Start_TimerNode::~DM_Start_TimerNode()
{
    running_.store(false);
    if (th_.joinable())
        th_.join();
}

void DM_Start_TimerNode::loop()
{
    // pthread_setname_np(pthread_self(), "dm_start");
    // thread_to_rt(20, 2);

    constexpr auto period = std::chrono::milliseconds(200);

    auto next = std::chrono::steady_clock::now();

    std::size_t i = 0;
    std::size_t j = 0;

    while (running_.load(std::memory_order_acquire))
    {
        next += period;
        std::this_thread::sleep_until(next);

        if (j == i)
        {
            if (dms_[i] && dms_[i]->ERR != 1)
                dms_[i]->DM_FD_Clear_Err();
            i++;
        }
        else
        {
            if (dms_[i] && dms_[i]->ERR != 1)
                dms_[i]->DM_FD_Start();
            j = i;
        }

        if (i >= dms_.size())
            i = 0;
    }
}
