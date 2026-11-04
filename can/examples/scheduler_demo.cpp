// SPDX-License-Identifier: GPL-3.0
//
// scheduler_demo.cpp —— A_Master_Control_2 的「可调度」用法示例
//
// 两种跑法：
//   ./scheduler_demo can0 legacy   原版行为（SELECT + QUEUE，一帧不改）
//   ./scheduler_demo can0 low      低延迟（BUSY_POLL + DIRECT，自己掌控节奏）
//
// 为什么需要「可调度」：原版的 transmit() 是「扔进队列就返回」，真正的发送在
// 内部 TX 线程里，条件变量唤醒 5~20us、失败还 sleep 1ms×3 重试，延迟被藏起来
// 但并没有消失，也无法观测。低延迟场景要的是「我这个周期的这一帧，什么时候
// 真正写进内核」——所以 DIRECT 模式把 ::write() 交回调用者线程，返回值就是答案。
//
// 注意 RLIMIT_RTTIME：BUSY_POLL + SCHED_FIFO 的线程如果连续 200ms 不阻塞，
// 内核会直接 SIGKILL 整个进程（默认 RLIMIT_RTTIME=200000us）。库里的
// CanScheduleConfig::rt_budget_us 就是干这个的，默认每 5ms 让出 20us。
//
// 没有真实 can0 也能跑：换 vcan0 即可（见 README §自检）。

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include <linux/can.h>
#include <linux/can/raw.h>

#include "protocol/can.hpp"

using Clock = std::chrono::steady_clock;

static double to_us(Clock::duration d) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(d).count() / 1000.0;
}

// ─────────────────────────────────────────────────────────────────────────────
// legacy：全默认配置，行为和原版 roboparty_motors 一致
// ─────────────────────────────────────────────────────────────────────────────
static int run_legacy(const std::string& iface) {
    CanScheduleConfig cfg;   // 全默认：SELECT + QUEUE
    cfg.rx_priority = 0;     // 容器里通常没有 CAP_SYS_NICE，避免刷错误日志
    cfg.tx_priority = 0;

    std::shared_ptr<MotorsSocketCANFD> bus;
    try {
        bus = MotorsSocketCANFD::get(iface, cfg);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "open %s failed: %s\n", iface.c_str(), e.what());
        return 1;
    }

    std::printf("[legacy] iface=%s wait=SELECT tx=QUEUE（与原版一致）\n", iface.c_str());

    std::atomic<uint64_t> rx_count{0};
    // vcan 会把发出去的帧回环回来，所以这里能数到自己的帧（真机上是电机回帧）
    bus->add_canfd_callback([&rx_count](const canfd_frame&) { ++rx_count; });

    // 200 Hz 跑 2 秒：transmit() 只是入队，真正的写在内核/内部线程里
    const auto t_end = Clock::now() + std::chrono::seconds(2);
    auto next = Clock::now();
    uint64_t queued = 0;
    while (Clock::now() < t_end) {
        canfd_frame f{};
        f.can_id = 0x400;
        f.len    = 64;
        f.flags  = CANFD_BRS | CANFD_FDF;   // ★ FDF 必带，否则内核按经典帧发
        std::memset(f.data, 0x11, sizeof(f.data));
        bus->transmit(f);   // 返回 void：入队成功与否不可观测（原版语义）
        ++queued;

        next += std::chrono::milliseconds(5);
        std::this_thread::sleep_until(next);
    }

    std::printf("[legacy] queued=%llu rx=%llu（transmit 返回 0 只代表入队成功）\n",
                (unsigned long long)queued, (unsigned long long)rx_count.load());
    return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// low：BUSY_POLL + DIRECT —— 收、算、发全在调用者线程的一个节拍里
// ─────────────────────────────────────────────────────────────────────────────
static int run_low_latency(const std::string& iface) {
    CanScheduleConfig cfg;
    cfg.wait_mode    = CanWaitMode::BUSY_POLL;  // RX 线程不睡，抢第一时间收
    cfg.tx_mode      = CanTxMode::DIRECT;       // 发送回到调用者线程，延迟可观测
    cfg.rx_cpu       = 2;                       // RX 独占 2 号核
    cfg.tx_cpu       = 3;                       // 与 RX 分开（本示例 DIRECT 无 TX 线程）
    cfg.rx_priority  = 60;                      // SCHED_FIFO 60（靠 RLIMIT_RTPRIO=99，无需 root）
    cfg.tx_priority  = 0;
    cfg.rt_budget_us = 5000;                    // 每 5ms 让出 20us，躲开 RLIMIT_RTTIME

    std::shared_ptr<MotorsSocketCANFD> bus;
    try {
        bus = MotorsSocketCANFD::get(iface, cfg);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "open %s failed: %s\n", iface.c_str(), e.what());
        return 1;
    }

    std::printf("[low] iface=%s wait=BUSY_POLL tx=DIRECT rx_cpu=%d\n", iface.c_str(), cfg.rx_cpu);

    std::atomic<uint64_t> rx_count{0};
    // vcan 会把发出去的帧回环回来，所以这里能数到自己的帧（真机上是电机回帧）
    bus->add_canfd_callback([&rx_count](const canfd_frame&) { ++rx_count; });

    const int  period_us = 1000;                              // 1 kHz
    const auto t_end     = Clock::now() + std::chrono::seconds(5);
    auto       next      = Clock::now();

    uint64_t sent = 0, busy = 0;
    double   lat_sum = 0, lat_max = 0, lat_p99 = 0;
    static double samples[20000];
    size_t   n_samples = 0;

    while (Clock::now() < t_end) {
        // 1. 收：把内核里所有就绪的帧取空（回调在调用者线程里同步执行）
        bus->poll();

        // 2. 算：这里放你的控制律
        canfd_frame f{};
        f.can_id = 0x400;
        f.len    = 64;
        f.flags  = CANFD_BRS | CANFD_FDF;
        std::memset(f.data, 0x11, sizeof(f.data));

        // 3. 发：直发。返回值就是这一帧的真实结果，没有「延迟被藏起来」
        const auto t0 = Clock::now();
        const int  rc = bus->tx_send_now(f);
        const auto t1 = Clock::now();

        if (rc == 0) {
            const double us = to_us(t1 - t0);
            lat_sum += us;
            if (us > lat_max) lat_max = us;
            if (n_samples < 20000) samples[n_samples++] = us;
            ++sent;
        } else if (rc == -EAGAIN || rc == -ENOBUFS) {
            ++busy;   // 总线忙：唯一需要退避的地方，而且它现在可观测
        }

        next += std::chrono::microseconds(period_us);
        std::this_thread::sleep_until(next);
    }

    if (n_samples) {
        std::sort(samples, samples + n_samples);
        const size_t idx = n_samples * 99 / 100;
        lat_p99 = samples[idx < n_samples ? idx : n_samples - 1];
    }

    std::printf("[low] sent=%llu busy=%llu rx=%llu | tx_send_now avg=%.2fus p99=%.2fus max=%.2fus\n",
                (unsigned long long)sent, (unsigned long long)busy,
                (unsigned long long)rx_count.load(),
                n_samples ? lat_sum / n_samples : 0.0, lat_p99, lat_max);
    return 0;
}

int main(int argc, char** argv) {
    const std::string iface = argc > 1 ? argv[1] : "vcan0";
    const std::string mode  = argc > 2 ? argv[2] : "legacy";
    if (mode == "legacy") return run_legacy(iface);
    if (mode == "low")    return run_low_latency(iface);
    std::fprintf(stderr, "usage: %s <can_iface> [legacy|low]\n", argv[0]);
    return 2;
}
