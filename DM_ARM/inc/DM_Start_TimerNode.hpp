#ifndef __DM_START_TIMER_NODE_HPP__
#define __DM_START_TIMER_NODE_HPP__

// 上电初始化：每 200ms 推进一台电机，先清错再使能

#include "ArmState.hpp"

#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>

class DM_Start_TimerNode : public rclcpp::Node
{
public:
    explicit DM_Start_TimerNode(const DmArray &dms);
    ~DM_Start_TimerNode() override;

private:
    void loop();

    DmArray dms_;
    std::thread th_;
    std::atomic<bool> running_{true};
};

#endif // __DM_START_TIMER_NODE_HPP__
