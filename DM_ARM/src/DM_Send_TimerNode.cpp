#include "DM_TimerNodes.hpp"
#include "Rtutil.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

DM_Send_TimerNode::DM_Send_TimerNode(const DmArray &dms)
    : Node("DM_Send_TimerNode"), dms_(dms)
{
    for (auto &c : fail_cnt_) c.store(0, std::memory_order_relaxed);
    th_ = std::thread([this] { sender_loop(); });
}

DM_Send_TimerNode::~DM_Send_TimerNode()
{
    running_.store(false);
    if (th_.joinable())
        th_.join();
}

void DM_Send_TimerNode::sender_loop()
{
    // 发送轨独占 cpu4（core 8，4.9GHz P 核）；can0 收帧线程独占 cpu6（core 12）。
    // 两者是不同物理核，互不抢执行单元，也不再靠优先级互相压制。
    rtutil::setup_rt_thread("dm_tx_6k",
                            40'000, 166'666,
                            /*fifo_prio=*/80, /*cpu=*/4);

    // 6 kHz 节拍：166.666 us 一拍，六台轮转 → 每台 1 kHz；
    // 提前 60 us 唤醒 + 自旋对齐，吃掉唤醒抖动。
    // 注意：gs_usb 单通道实测上限约 9 kHz 轮询（≈18k 帧/s 双向），
    //       6 kHz（12k 帧/s）留了约 1/3 余量，是这条链路的安全工作点。
    rtutil::PeriodicLoop tick(std::chrono::nanoseconds(166'666),
                              std::chrono::microseconds(60),
                              &g_tx_skip);

    std::size_t i = 0;

    // ★ 每秒打一次发送状态（调试用）
    //   fail : DM_FD_MIT 返回非 DM_OK 的次数（含"电机没使能所以压根没发"）
    //   werr : MOTOR_DM 内部 write() 失败累计（tx_send_now 返回 < 0）
    //   err  : 电机反馈的错误码，1 = 正常；0 = 还没使能/没收到反馈
    //   三者一起看才能分清：是没使能(err!=1)、还是真的发不出去(werr涨)。
    //   注意这行 fprintf 本身会带来几十 us 抖动，只适合调试期；
    //   稳定运行后建议改成"数值变化时才打"或直接去掉。
    auto next_report = std::chrono::steady_clock::now() + std::chrono::seconds(1);

    while (running_.load(std::memory_order_acquire))
    {
        tick.wait_next();
        if (dms_[i] && dms_[i]->DM_FD_MIT(0.f, 0.f, 0.f, 0.f,
                                          g_arm_torque.get(i)) != DM_OK)
            fail_cnt_[i].fetch_add(1, std::memory_order_relaxed);

        if (++i >= dms_.size())
            i = 0;

        const auto now = std::chrono::steady_clock::now();
        if (now >= next_report)
        {
            next_report = now + std::chrono::seconds(1);
            std::fprintf(stderr,
                         "[tx] fail=%u %u %u %u %u %u  "
                         "werr=%u %u %u %u %u %u  "
                         "err=%d %d %d %d %d %d  skip=%u\n",
                         fail_cnt_[0].load(std::memory_order_relaxed),
                         fail_cnt_[1].load(std::memory_order_relaxed),
                         fail_cnt_[2].load(std::memory_order_relaxed),
                         fail_cnt_[3].load(std::memory_order_relaxed),
                         fail_cnt_[4].load(std::memory_order_relaxed),
                         fail_cnt_[5].load(std::memory_order_relaxed),
                         dms_[0]->motor_send_error_cnt,
                         dms_[1]->motor_send_error_cnt,
                         dms_[2]->motor_send_error_cnt,
                         dms_[3]->motor_send_error_cnt,
                         dms_[4]->motor_send_error_cnt,
                         dms_[5]->motor_send_error_cnt,
                         dms_[0]->ERR, dms_[1]->ERR, dms_[2]->ERR,
                         dms_[3]->ERR, dms_[4]->ERR, dms_[5]->ERR,
                         g_tx_skip.load(std::memory_order_relaxed));
        }
    }
}
