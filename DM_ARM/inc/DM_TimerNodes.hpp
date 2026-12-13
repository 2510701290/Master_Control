#ifndef __DM_TIMER_NODES_HPP__
#define __DM_TIMER_NODES_HPP__

// 三个定时器节点的统一声明：main.cpp 只包含这一个头文件即可。
//   DM_Send_TimerNode.cpp       —— 周期发送（1ms 轮流给六台电机发 MIT 帧）
//   DM_Start_TimerNode.cpp      —— 上电初始化（200ms 清错 / 使能）
//   DM_Watch_Dog_TimerNode.cpp  —— 看门狗（200ms 喂狗）

#include "DM_Motor/DM_Motor.hpp"

#include <array>
#include <memory>
#include <atomic>
#include <thread>
#include <condition_variable>

#include <rclcpp/rclcpp.hpp>
#include <mutex>

inline constexpr std::size_t JOINT_NUM = 6;

// 六台达妙电机，节点构造时统一用这个别名传进来
using DmArray = std::array<std::shared_ptr<MOTOR_DM>, 6>;

inline std::atomic<uint32_t> g_tx_skip{0};

struct ArmState
{
    // 计算使能
    std::atomic<bool> Cal_En{false};
    std::atomic<bool> G_En{false};
    std::array<std::atomic<bool>, JOINT_NUM> Cal_ID_En;
    void set(std::size_t i, float p, float v)
    {
        if (i >= JOINT_NUM)                 // 防御：下标越界直接丢弃
            return;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            pos_[i]  = p;
            vel_[i]  = v;
            valid_  |= static_cast<uint8_t>(1u << i);
            EN_Motor  |= static_cast<uint8_t>(1u << i);   // 标记"这批里哪台有更新"
        }
        cv_.notify_one();          // 放锁之后再通知，避免被唤醒的线程立刻又阻塞
    }

    // 消费线程：阻塞到 EN_Motor 非 0，返回本次更新的电机掩码 + 位置/速度全量快照
    uint8_t wait(std::array<float, JOINT_NUM>& pos, std::array<float, JOINT_NUM>& vel)
    {
        std::unique_lock<std::mutex> lk(mtx_);
        cv_.wait(lk, [this] { return EN_Motor != 0 || stop_; });
        const uint8_t mask = EN_Motor;
        EN_Motor = 0;                 // 消费掉，下次再等新的
        pos = pos_;                   // 锁内拷 48 字节，纳秒级
        vel = vel_;
        return mask;
    }

    // 非阻塞读全量位置/速度快照（固定节拍的动力学补偿用，不等待更新）
    void snapshot(std::array<float, JOINT_NUM>& pos, std::array<float, JOINT_NUM>& vel)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        pos = pos_;
        vel = vel_;
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lk(mtx_);
            stop_ = true;
        }
        cv_.notify_all();
    }

private:
    std::array<float, JOINT_NUM> pos_{};
    std::array<float, JOINT_NUM> vel_{};
    uint8_t valid_ = 0;
    uint8_t EN_Motor = 0;
    bool    stop_  = false;
    std::mutex mtx_;
    std::condition_variable cv_;
};
inline ArmState g_arm;


struct Arm_Torque
{
    Arm_Torque() noexcept
    {
        for (auto &t : tau_)
            t.store(0.0f, std::memory_order_relaxed);
    }

    // 写
    void set(std::size_t i, float t) noexcept
    {
        tau_[i].store(t, std::memory_order_relaxed);
    }

    // 读
    float get(std::size_t i) const noexcept
    {
        return tau_[i].load(std::memory_order_relaxed);
    }

    void snapshot(std::array<float, JOINT_NUM> &out) const noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            out[i] = tau_[i].load(std::memory_order_relaxed);
    }

    void zero() noexcept
    {
        for (auto &t : tau_)
            t.store(0.0f, std::memory_order_relaxed);
    }

private:
    std::array<std::atomic<float>, JOINT_NUM> tau_{};
};
inline Arm_Torque g_arm_torque;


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

// 上电初始化：每 200ms 推进一台电机，先清错再使能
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

// 看门狗：每 200ms 给六台电机全部喂一次狗，并决定是否允许计算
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

#endif // __DM_TIMER_NODES_HPP__
