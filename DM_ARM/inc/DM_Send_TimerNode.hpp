#ifndef __DM_SEND_TIMER_NODE_HPP__
#define __DM_SEND_TIMER_NODE_HPP__

// 周期发送：6kHz 轮流给六台电机发 MIT 帧（每台 1kHz）

#include "ArmState.hpp"

#include <array>
#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>

class DM_Send_TimerNode : public rclcpp::Node
{
public:
    explicit DM_Send_TimerNode(const DmArray &dms);
    ~DM_Send_TimerNode() override;

private:
    void sender_loop();

    DmArray dms_;
    std::thread th_;
    std::atomic<bool> running_{true};
    std::array<std::atomic<uint32_t>, 6> fail_cnt_{};
};

#endif // __DM_SEND_TIMER_NODE_HPP__
