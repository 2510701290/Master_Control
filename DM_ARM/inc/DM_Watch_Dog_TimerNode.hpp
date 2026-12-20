#ifndef __DM_WATCH_DOG_TIMER_NODE_HPP__
#define __DM_WATCH_DOG_TIMER_NODE_HPP__

// 看门狗：每 200ms 给六台电机全部喂一次狗，并决定是否允许计算

#include "ArmState.hpp"

#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>

class DM_Watch_Dog_TimerNode : public rclcpp::Node
{
public:
    explicit DM_Watch_Dog_TimerNode(const DmArray &dms);
    ~DM_Watch_Dog_TimerNode() override;

private:
    void loop();

    DmArray dms_;
    std::thread th_;
    std::atomic<bool> running_{true};
    bool cal_en_last_ = false;      // 上次的"全部正常"状态，用于边沿触发
};

#endif // __DM_WATCH_DOG_TIMER_NODE_HPP__
