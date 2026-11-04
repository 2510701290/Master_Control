// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2026 wentywenty

#pragma once

#include <linux/can.h>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <spdlog/spdlog.h>
#include <spdlog/sinks/stdout_color_sinks.h>

// Callback type shared by all CAN backends.
// 一条总线上只有一个回调：任何一帧都进它，按不按 can_id 分流由回调自己决定。
using CanCbkFunc = std::function<void(const can_frame&)>;

/**
 * @brief Abstract interface for classic CAN communication backends.
 *
 * Concrete implementations:
 *   - MotorsSocketCAN: Linux SocketCAN (direct CAN 2.0)
 *   - MotorsEthercatCAN: EtherCAT-to-CAN bridge
 *
 * All backends share the same transmit/callback API, allowing motor drivers
 * to switch transport transparently.
 */

// ============================================================================
//  §调度相关（A_Master_Control_2 新增）
//  原版 roboparty_motors 把 I/O 完全封在 thread 里：业务方只能 transmit() 后
//  等回调。要做「调度」就需要能在自己的循环里显式地 poll / flush。
//  下面这组枚举与结构体把「怎么睡、怎么发」变成可选参数，默认值 = 原版行为。
// ============================================================================

/// 接收侧的等待策略
enum class CanWaitMode {
    SELECT,       ///< 原版行为：select() 超时 TIMEOUT_USEC（默认，兼容旧代码）
    BUSY_POLL,    ///< 忙等：不睡，自己 pin 住这颗核。延迟最低，吃掉整颗核
    BLOCKING,     ///< 阻塞在内核里等（read 不带 O_NONBLOCK 的语义，最省 CPU）
};

/// 发送侧的投递策略
enum class CanTxMode {
    QUEUE,        ///< 原版行为：push 进 lockfree 队列 + 条件变量唤醒 can_tx 线程
    DIRECT,       ///< 调用者线程里直接 ::write()，不进队列、不等线程（延迟最低）
};

/// 调度参数。全部有默认值，构造时传进来即可。
struct CanScheduleConfig {
    CanWaitMode wait_mode   = CanWaitMode::SELECT;   ///< 默认与原版一致
    CanTxMode   tx_mode     = CanTxMode::QUEUE;      ///< 默认与原版一致
    int         timeout_us  = 0;      ///< SELECT 模式的超时；0 = 用原版常量 1000us
    int         cpu         = -1;     ///< RX/TX 线程绑核；-1 = 用原版 port_num%little_cores
    int         rx_cpu      = -1;     ///< 单独指定 RX 绑核（-1 = 跟随 cpu）
    int         tx_cpu      = -1;     ///< 单独指定 TX 绑核（-1 = 跟随 cpu；解耦后建议与 rx 分开）
    int         rx_priority = 48;     ///< SCHED_FIFO 优先级（0 = 不切换调度策略）
    int         tx_priority = 48;
    int         send_sleep_us = 0;    ///< 每次成功发送后强制睡 N 微秒（原版 set_send_sleep）
    size_t      tx_queue_size = 4096; ///< TX 队列深度（DIRECT 模式忽略）
    bool        mlock       = false;  ///< 是否 mlockall（配合 BUSY_POLL 使用）

    // ── RLIMIT_RTTIME 保护 ────────────────────────────────────────────────
    // Linux 的 RLIMIT_RTTIME 默认只有 200ms：一个 SCHED_FIFO 线程如果连续
    // 忙等超过这个时间且一次阻塞系统调用都不做，**内核会直接 SIGKILL 整个进程**
    // （不是慢，是当场被杀，dmesg 里也没有 OOM 记录，非常难查）。
    // BUSY_POLL / BLOCKING 的 RX 线程天然会长时间不阻塞，所以必须定期让出一次。
    // rt_budget_us = 连续占用 RT 的时间上限；超了就 nanosleep(rt_yield_us)。
    // 代价：每 rt_budget_us 有 rt_yield_us 的时间不收帧。
    // 若你用 `prlimit --rttime=unlimited` 放开了限制，可把 rt_budget_us 设 0 关闭。
    int         rt_budget_us = 5000;  ///< 0 = 不保护（除非已放开 RLIMIT_RTTIME）
    int         rt_yield_us  = 20;    ///< 让出时长
};

class MotorsSocketCAN;

class MotorsCAN {
public:
    virtual ~MotorsCAN() = default;

    /// Send a CAN frame.
    virtual void transmit(const can_frame& frame) = 0;

    /// 注册接收回调。整条总线只有这一个回调，后注册的覆盖前一个。
    /// 收到的**任何**一帧都会进来，需要按 ID 分流请在回调内部判断 frame.can_id。
    virtual void add_can_callback(const CanCbkFunc& callback) = 0;

    /// 清掉接收回调（回调执行中调用是安全的：只会影响之后收到的帧）。
    virtual void clear_can_callbacks() = 0;

    /**
     * @brief Factory: create or retrieve a CAN backend instance.
     * @param interface  Interface name (e.g. "can0", or EtherCAT master name)
     * @param backend    Backend type: "socketcan" (default) | "ethercat"
     */
    static std::shared_ptr<MotorsCAN> get(
        const std::string& interface,
        const std::string& backend = "socketcan");

    static void init_logger(std::shared_ptr<spdlog::logger> logger);

    // ---- §调度（A_Master_Control_2 新增）----
    /// 在自己的线程里显式收一批帧（配合 CanWaitMode / CanTxMode 使用）。
    /// 返回本次处理的帧数。未实现的 backend 默认返回 -1。
    virtual int  poll() { return -1; }
    /// 取一次内核里已就绪的帧（不阻塞），返回帧数；无帧返回 0。
    virtual int  rx_flush() { return -1; }
    /// 直接发送（DIRECT 模式下的底层入口）。失败返回负 errno。
    virtual int  tx_send_now(const can_frame& frame) { (void)frame; return -1; }
    /// 取/改调度参数（运行时可热切换 wait/tx 模式）。
    virtual CanScheduleConfig schedule() const { return CanScheduleConfig{}; }
    virtual void set_schedule(const CanScheduleConfig&) {}

protected:
    MotorsCAN() = default;
    inline static std::shared_ptr<spdlog::logger> logger_ = nullptr;

    inline static void ensure_logger() {
        if (!logger_) {
            logger_ = spdlog::get("motors");
            if (!logger_) {
                std::vector<spdlog::sink_ptr> sinks;
                sinks.push_back(std::make_shared<spdlog::sinks::stderr_color_sink_st>());
                logger_ = std::make_shared<spdlog::logger>("motors", std::begin(sinks), std::end(sinks));
                spdlog::register_logger(logger_);
            }
        }
    }
};

inline void MotorsCAN::init_logger(std::shared_ptr<spdlog::logger> logger) { logger_ = logger; }
