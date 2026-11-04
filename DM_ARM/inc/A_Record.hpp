#ifndef __A_Record_HPP__
#define __A_Record_HPP__

// DmArray / JOINT_NUM 都来自这里，不要再本地重定义一份
#include "DM_TimerNodes.hpp"

#include <atomic>
#include <cstdint>
#include <fstream>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

class Record_Node : public rclcpp::Node
{
public:
    explicit Record_Node(const DmArray &dms, std::string path = {});
    ~Record_Node() override;

private:
    void loop();

    // dms
    DmArray dms_;
    std::thread th_;

    // record
    std::atomic<bool> running_{true};
    std::ofstream ofs_;
    std::string path_;
};

#endif