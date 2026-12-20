#ifndef __DM_TRAJ_REPLAN_NODE_HPP__
#define __DM_TRAJ_REPLAN_NODE_HPP__

// 轨迹监控：当前角度与轨迹终端角度相差过大时，自动重新规划轨迹
// 自动重规划优先级最低（TRAJ_PRIO_MIN），不会覆盖 Key 等高优先级轨迹

#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>

class DM_Traj_Replan_Node : public rclcpp::Node
{
public:
    DM_Traj_Replan_Node();
    ~DM_Traj_Replan_Node() override;

private:
    void loop();

    std::thread th_;
    std::atomic<bool> running_{true};
};

#endif // __DM_TRAJ_REPLAN_NODE_HPP__
