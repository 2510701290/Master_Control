#include "ArmState.hpp"
#include "A_Record.hpp"
#include "DM_Send_TimerNode.hpp"
#include "DM_Start_TimerNode.hpp"
#include "DM_Watch_Dog_TimerNode.hpp"
#include "DM_Arm_Cal_Node.hpp"
#include "DM_Traj_Replan_Node.hpp"

#include "protocol/can.hpp"
#include "DM_Motor/DM_Motor.hpp"
#include "Key.hpp"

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

static bool update_one_fd([[maybe_unused]] std::size_t idx, const std::shared_ptr<MOTOR_DM>& dm, const canfd_frame& f)
{
    // DM_update 内部会校验 can_id 是否等于这台电机的 RX_ID，不匹配返回 DM_ERROR
    if (!dm || dm->DM_update(f) != DM_OK)
        return false;

    return true;
}
std::shared_ptr<MotorsSocketCANFD> bus0;
std::shared_ptr<MotorsSocketCANFD> bus1;

const CanBusConfig can0_bus_cfg = {
    .bitrate = 1000000,
    .dbitrate = 5000000,
    .sample_point = 0.75,
    .dsample_point = 0.75,
    .loopback = false
};

const CanBusConfig can1_bus_cfg = {
    .bitrate = 1000000,
    .loopback = true
};

const CanScheduleConfig can0_sch_cfg = {
    .wait_mode   = CanWaitMode::SELECT,   // 1ms 超时轮询，不忙等
    .tx_mode     = CanTxMode::DIRECT,     // ★ 砍掉 canfd_tx 线程
    .timeout_us  = 0,                     // 0 = 用库默认 FD_TIMEOUT_USEC(1000us)
    .rx_cpu      = 6,                     // 独立物理核（core 12），与 TX 的 cpu4 互不相干
    .rx_priority = 60                     // 分核后不再需要靠优先级抢核，保留 60 兜底
};

[[maybe_unused]] const CanScheduleConfig can1_sch_cfg = {
    .wait_mode   = CanWaitMode::SELECT,
    .tx_mode     = CanTxMode::DIRECT,
    .timeout_us  = 5000,                  // 回环 5ms 醒一次就够，省 CPU
    .rx_cpu      = 2,                     // 独立一颗核（core 4），不与 can0 争
    .rx_priority = 0                      // ★ 0 = 不切 SCHED_FIFO，走 CFS
};

void can0_rx_callback(const canfd_frame& f)
{  
    static float fk_reset_angle[5] = {0.0000f, 1.5651f,-0.4566f, 0.0000f, 0.0449175835f};
    // 六个电机的电机角→关节角分别显式换算，不使用循环
    if (update_one_fd(0, dm_1, f)) 
    {
        const float jp = dm_1->mang_inf - fk_reset_angle[0];
        const float jv = dm_1->sp;
        g_arm.set(0, dm_1->mang_inf, dm_1->sp, jp, jv);
        dm_1->update_PI_mang_inf_basic_zeromang();
        return;
    }
    if (update_one_fd(1, dm_2, f))
    {
        const float jp = -(dm_2->mang_inf - fk_reset_angle[1]);
        const float jv = -dm_2->sp;
        g_arm.set(1, dm_2->mang_inf, dm_2->sp, jp, jv);
        dm_2->update_PI_mang_inf_basic_zeromang();
        return;
    }
    if (update_one_fd(2, dm_3, f))
    {
        const float jp = (dm_3->mang_inf - fk_reset_angle[2]) / 1.5f;
        const float jv = dm_3->sp / 1.5f;
        g_arm.set(2, dm_3->mang_inf, dm_3->sp, jp, jv);
        dm_3->update_PI_mang_inf_basic_zeromang();
        return;
    }
    if (update_one_fd(3, dm_4, f))
    {
        const float jp = -(dm_4->mang_inf - fk_reset_angle[3]);
        const float jv = -dm_4->sp;
        g_arm.set(3, dm_4->mang_inf, dm_4->sp, jp, jv);
        dm_4->update_PI_mang_inf_basic_zeromang();
        return;
    }
    if (update_one_fd(4, dm_5, f))
    {
        const float jp = dm_5->mang_inf - fk_reset_angle[4];
        const float jv = dm_5->sp;
        g_arm.set(4, dm_5->mang_inf, dm_5->sp, jp, jv);
        dm_5->update_PI_mang_inf_basic_zeromang();
        return;
    }
    if(update_one_fd(5, dm_6, f))
    {
        const float jp = dm_6->mang_inf;
        const float jv = dm_6->sp;
        g_arm.set(5, dm_6->mang_inf, dm_6->sp, jp, jv);
        dm_6->update_PI_mang_inf_basic_zeromang();
        return;
    }
}

int main(int argc, char **argv)
{
    std::string err_msg;
    if(!MotorsSocketCANFD::configure("can0", can0_bus_cfg, &err_msg))
        fprintf(stderr, "%s", err_msg.c_str());

    bus0 = MotorsSocketCANFD::get("can0",can0_sch_cfg);
    bus0->add_canfd_callback(can0_rx_callback);

    dm_1 = std::make_shared<MOTOR_DM>(0x11, 0x01, bus0.get(), -PI, PI, -45.0f, 45.0f, -28.0f, 28.0f);
    dm_2 = std::make_shared<MOTOR_DM>(0x12, 0x02, bus0.get(), -PI, PI, -45.0f, 45.0f, -120.0f, 120.0f);
    dm_3 = std::make_shared<MOTOR_DM>(0x13, 0x03, bus0.get(), -PI, PI, -45.0f, 45.0f, -28.0f, 28.0f);
    dm_4 = std::make_shared<MOTOR_DM>(0x14, 0x04, bus0.get(), -PI, PI, -45.0f, 45.0f, -10.0f, 10.0f);
    dm_5 = std::make_shared<MOTOR_DM>(0x15, 0x05, bus0.get(), -PI, PI, -45.0f, 45.0f, -10.0f, 10.0f);
    dm_6 = std::make_shared<MOTOR_DM>(0x16, 0x06, bus0.get(), -PI, PI, -45.0f, 45.0f, -10.0f, 10.0f);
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
    auto node5 = std::make_shared<Key_TimerNode>();
    auto node6 = std::make_shared<Record_Node>(dms);
    auto node7 = std::make_shared<DM_Traj_Replan_Node>();


    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node1);
    executor.add_node(node2);
    executor.add_node(node3);
    executor.add_node(node4);
    executor.add_node(node5);
    executor.add_node(node6);
    executor.add_node(node7);
    executor.spin();

    // ★ 退出顺序：先摘回调，再由 bus 析构 join 收帧线程，
    //   最后才是全局 dm_* 的静态析构（否则收帧线程会解引用已释放的 dm）
    bus0->clear_canfd_callbacks();
    rclcpp::shutdown();
    bus0.reset();
    return 0;
}
