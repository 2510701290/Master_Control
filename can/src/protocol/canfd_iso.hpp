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

// Callback type shared by all CANFD backends.
// 一条总线上只有一个回调：任何一帧都进它，按不按 can_id 分流由回调自己决定。
using CanFdCbkFunc = std::function<void(const canfd_frame&)>;


// ============================================================================
//  §调度相关（A_Master_Control_2 新增）
//  CANFD 侧与 CAN 侧使用同一组调度枚举；定义集中在 can_iso.hpp，
//  这里做一次 include 保证只 include canfd_iso.hpp 的代码也能编过。
// ============================================================================
#include "protocol/can_iso.hpp"

class MotorsSocketCANFD;

/**
 * @brief Abstract interface for CANFD communication backends.
 *
 * Concrete implementations:
 *   - MotorsSocketCANFD: Linux SocketCAN (direct CANFD)
 *   - MotorsEthercatCANFD: EtherCAT-to-CANFD bridge
 *
 * All backends share the same transmit/callback API, allowing motor drivers
 * to switch transport transparently.
 */
class MotorsCANFD {
public:
    virtual ~MotorsCANFD() = default;

    /// Send a CANFD frame.
    virtual void transmit(const canfd_frame& frame) = 0;

    /// 注册接收回调。整条总线只有这一个回调，后注册的覆盖前一个。
    /// 收到的**任何**一帧都会进来，需要按 ID 分流请在回调内部判断 frame.can_id。
    virtual void add_canfd_callback(const CanFdCbkFunc& callback) = 0;

    /// 清掉接收回调（回调执行中调用是安全的：只会影响之后收到的帧）。
    virtual void clear_canfd_callbacks() = 0;

    /**
     * @brief Factory: create or retrieve a CANFD backend instance.
     * @param interface  Interface name (e.g. "can0", or EtherCAT master name)
     * @param backend   Backend type: "socketcan" (default) | "ethercat" | "shm"
     */
    static std::shared_ptr<MotorsCANFD> get(
        const std::string& interface,
        const std::string& backend = "socketcan");

    static void init_logger(std::shared_ptr<spdlog::logger> logger);

    // ---- §调度（A_Master_Control_2 新增）----
    virtual int  poll() { return -1; }
    virtual int  rx_flush() { return -1; }
    virtual int  tx_send_now(const canfd_frame& frame) { (void)frame; return -1; }
    virtual CanScheduleConfig schedule() const { return CanScheduleConfig{}; }
    virtual void set_schedule(const CanScheduleConfig&) {}

protected:
    MotorsCANFD() = default;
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

inline void MotorsCANFD::init_logger(std::shared_ptr<spdlog::logger> logger) { logger_ = logger; }
