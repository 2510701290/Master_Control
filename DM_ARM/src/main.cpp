#include "DM_TimerNodes.hpp"
#include "A_Record.hpp"

#include "protocol/can.hpp"
#include "DM_Motor/DM_Motor.hpp"

#include <linux/can.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <thread>
#include <condition_variable>
#include <mutex>
#include <array>

#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

static std::shared_ptr<MOTOR_DM> dm_1;
static std::shared_ptr<MOTOR_DM> dm_2;
static std::shared_ptr<MOTOR_DM> dm_3;
static std::shared_ptr<MOTOR_DM> dm_4;
static std::shared_ptr<MOTOR_DM> dm_5;
static std::shared_ptr<MOTOR_DM> dm_6;

static std::atomic<bool>          g_stop{false};
static std::atomic<bool>          get_frame{false};

static bool update_one_fd(std::size_t idx, const std::shared_ptr<MOTOR_DM>& dm, const canfd_frame& f)
{
    // DM_update 内部会校验 can_id 是否等于这台电机的 RX_ID，不匹配返回 DM_ERROR
    if (!dm || dm->DM_update(f) != DM_OK)
        return false;

    dm->update_PI_mang_inf_basic_zeromang();
    g_arm.set(idx, dm->mang_inf);
    return true;
}

std::shared_ptr<MotorsSocketCANFD> bus0;
std::shared_ptr<MotorsSocketCANFD> bus1;
const CanBusConfig can0_bus_cfg = {
    .bitrate = 1000000,
    .loopback = true
};
const CanBusConfig can1_bus_cfg = {
    .bitrate = 1000000,
    .dbitrate = 5000000,
    .sample_point = 0.75,
    .dsample_point = 0.75,
    .loopback = false
};

const CanScheduleConfig can1_sch_cfg = {
    .cpu = 2
};

void can1_rx_callback(const canfd_frame& f)
{
    if (update_one_fd(0, dm_1, f)) return;
    if (update_one_fd(1, dm_2, f)) return;
    if (update_one_fd(2, dm_3, f)) return;
    if (update_one_fd(3, dm_4, f)) return;
    if (update_one_fd(4, dm_5, f)) return;
    update_one_fd(5, dm_6, f);
}
int main(int argc, char **argv)
{
    std::string err_msg;
    if(!MotorsSocketCANFD::configure("can1", can1_bus_cfg, &err_msg))
        fprintf(stderr, "%s", err_msg.c_str());

    bus1 = MotorsSocketCANFD::get("can1",can1_sch_cfg);
    bus1->add_canfd_callback(can1_rx_callback);

    dm_1 = std::make_shared<MOTOR_DM>(0x11, 0x01, bus1.get(), -PI, PI, -45.0f, 45.0f, -28.0f, 28.0f);
    dm_2 = std::make_shared<MOTOR_DM>(0x12, 0x02, bus1.get(), -PI, PI, -45.0f, 45.0f, -120.0f, 120.0f);
    dm_3 = std::make_shared<MOTOR_DM>(0x13, 0x03, bus1.get(), -PI, PI, -45.0f, 45.0f, -28.0f, 28.0f);
    dm_4 = std::make_shared<MOTOR_DM>(0x14, 0x04, bus1.get(), -PI, PI, -45.0f, 45.0f, -10.0f, 10.0f);
    dm_5 = std::make_shared<MOTOR_DM>(0x15, 0x05, bus1.get(), -PI, PI, -45.0f, 45.0f, -10.0f, 10.0f);
    dm_6 = std::make_shared<MOTOR_DM>(0x16, 0x06, bus1.get(), -PI, PI, -45.0f, 45.0f, -10.0f, 10.0f);

    DmArray dms =
    {
        dm_1, dm_2, dm_3, dm_4, dm_5, dm_6
    };
    for(size_t i = 0; i < JOINT_NUM; i++)
    {
        dms[i]->DM_FD_Start();
        std::this_thread::sleep_for(1ms);
    }

    // ros2 node
    rclcpp::init(argc, argv);
    auto node1 = std::make_shared<DM_Send_TimerNode>(dms);
    auto node2 = std::make_shared<DM_Start_TimerNode>(dms);
    auto node3 = std::make_shared<DM_Watch_Dog_TimerNode>(dms);
    auto node4 = std::make_shared<DM_Arm_Cal_Node>();
    // auto node5 = std::make_shared<Record_Node>(dms);


    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node1);
    executor.add_node(node2);
    executor.add_node(node3);
    executor.add_node(node4);
    // executor.add_node(node5);
    executor.spin();

    // ★ 退出顺序：先摘回调，再由 bus1 析构 join 收帧线程，
    //   最后才是全局 dm_* 的静态析构（否则收帧线程会解引用已释放的 dm）
    bus1->clear_canfd_callbacks();
    rclcpp::shutdown();
    bus1.reset();
    return 0;
}
