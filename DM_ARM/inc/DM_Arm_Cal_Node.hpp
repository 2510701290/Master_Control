#ifndef __DM_ARM_CAL_NODE_HPP__
#define __DM_ARM_CAL_NODE_HPP__

// 1kHz 补偿计算：重力 + 动态 → g_arm_torque

#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>

class DM_Arm_Cal_Node : public rclcpp::Node
{
public:
    DM_Arm_Cal_Node();
    ~DM_Arm_Cal_Node() override;

private:
    void worker();

    std::thread th_;
    std::atomic<bool> running_{true};
};

#endif // __DM_ARM_CAL_NODE_HPP__
