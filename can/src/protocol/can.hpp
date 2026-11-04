// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2025-2026 Luo1imasi
// Copyright (C) 2026 wentywenty

/**
 * @file
 * 唯一的 SocketCAN 对外头：两个类都声明在这里。
 *
 *   MotorsSocketCAN    经典 CAN（can_frame，8 字节，CAN_MTU = 16）
 *   MotorsSocketCANFD  CAN FD  （canfd_frame，64 字节，CANFD_MTU = 72）
 *
 * 为什么是两个类而不是一个：
 *   - 帧结构在编译期就是两个不同类型（can_frame / canfd_frame），
 *     transmit 的签名没法同时兼容，硬合成一个类只能靠重载 + 运行期判别；
 *   - FD 必须显式开 CAN_RAW_FD_FRAMES，经典 CAN 的总线配置里没有它；
 *   - read 的缓冲区长度不同（CAN_MTU / CANFD_MTU），用错会截断帧。
 * 为什么共用一个头：
 *   - 两个头有 90% 相同的前置依赖，分开时每个使用方都要记得 include 两遍；
 *   - 同一份头里能一眼看到两者常量/接口的差异（TIMEOUT_USEC vs FD_TIMEOUT_USEC）。
 *
 * 实现仍然分在两个 .cpp 里（socket_can.cpp / socket_canfd.cpp），
 * 分别编进 libmotors_can.a 和 libmotors_canfd.a —— 只做经典 CAN 的工程可以只链前者。
 */

#pragma once

#include "protocol/can_iso.hpp"
#include "protocol/canfd_iso.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <pthread.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <boost/lockfree/queue.hpp>
#include <cerrno>
#include <condition_variable>
#include <cstdbool>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unordered_map>
#include <vector>

// ─────────────────────── 总线配置参数（两个类共用）───────────────────────
//  只描述"一条总线要什么参数"，不含总线名，也不含任何执行策略。
//  两个类的 configure() 各自用它生成自己那套 ip 参数。
struct CanBusConfig
{
    unsigned bitrate       = 1000000;  ///< 仲裁段波特率（bit/s）
    unsigned dbitrate      = 5000000;  ///< 数据段波特率（仅 CAN FD）
    double   sample_point  = 0.8;      ///< 仲裁段采样点，0 = 不传这个参数
    double   dsample_point = 0.8;      ///< 数据段采样点（仅 CAN FD），0 = 不传
    int      txqueuelen    = 1000;     ///< 发送队列长度，内核默认只有 10
    bool     loopback      = false;    ///< 回环自测：发出去的帧自己也收得到
    bool     listen_only   = false;    ///< 只听不发（量别人家的总线时用）
};

// ─────────────────────────── 经典 CAN ───────────────────────────

constexpr const int INIT_FD = -1;
constexpr const int TIMEOUT_SEC = 0;
constexpr const int TIMEOUT_USEC = 1000;
constexpr const int TX_QUEUE_SIZE = 4096;
constexpr const int MAX_RETRY_COUNT = 3;

using LFQueue = boost::lockfree::queue<can_frame, boost::lockfree::fixed_sized<true>>;

class MotorsSocketCAN : public MotorsCAN {
   private:
    std::string interface_;  // The network interface name
    int sockfd_ = -1;        // The file descriptor for the CAN socket
    std::atomic<bool> receiving_;
    LFQueue tx_queue_;
    std::mutex tx_mutex_;
    std::condition_variable tx_cv_;

    sockaddr_can addr_;      // The address of the CAN socket
    ifreq if_request_;       // The network interface request

    /// Receiving
    std::thread receiver_thread_;
    int  rx_pump();                                    ///< §调度：取空内核队列并分发
    void dispatch(const can_frame& frame);             ///< §调度：单帧分发
    static void bind_thread_to_core(const std::string& interface, int explicit_cpu, const char* tag);
    CanCbkFunc can_callback_;          ///< 唯一的接收回调，任何帧都进它
    std::mutex can_callback_mutex_;     ///< 保护回调的注册与分发

    /// Transmitting
    std::thread sender_thread_;
    std::atomic<int> send_sleep_us_{0};

    /// §调度（A_Master_Control_2 新增）
    CanScheduleConfig sched_;
    std::mutex tx_direct_mutex_;

    MotorsSocketCAN(const std::string& interface);
    MotorsSocketCAN(const std::string& interface, const CanScheduleConfig& cfg);

    static std::shared_ptr<MotorsSocketCAN> createInstance(const std::string& interface) {
        return std::shared_ptr<MotorsSocketCAN>(new MotorsSocketCAN(interface));
    }
    static std::shared_ptr<MotorsSocketCAN> createInstance(const std::string& interface,
                                                           const CanScheduleConfig& cfg) {
        return std::shared_ptr<MotorsSocketCAN>(new MotorsSocketCAN(interface, cfg));
    }
    static std::unordered_map<std::string, std::shared_ptr<MotorsSocketCAN>> instances_;

    void open(const std::string& interface);
    void close();

   public:
    MotorsSocketCAN(const MotorsSocketCAN &) = delete;
    MotorsSocketCAN &operator=(const MotorsSocketCAN &) = delete;
    ~MotorsSocketCAN() override;

    /// ★把 canX 配成经典 CAN 并 up（等价于连续三条 ip 命令）。
    /// 调用方自己传参数，库不写死总线名/波特率。成功返回 true；
    /// 失败返回 false，*error = "失败的命令 + 内核原文"（可为 nullptr）。
    /// 不需要本函数时，自己用 ip 配好再 get() 也一样。
    static bool configure(const std::string& interface,
                          const CanBusConfig& cfg = CanBusConfig(),
                          std::string* error = nullptr);

    static std::shared_ptr<MotorsSocketCAN> get(const std::string& interface);
    static std::shared_ptr<MotorsSocketCAN> get(const std::string& interface, const CanScheduleConfig& cfg);

    void transmit(const can_frame& frame) override;
    void add_can_callback(const CanCbkFunc& callback) override;
    void clear_can_callbacks() override;

    void set_send_sleep(int us) { send_sleep_us_ = us; }

    // ---- §调度（A_Master_Control_2 新增）----
    int  poll() override;
    int  rx_flush() override;
    int  tx_send_now(const can_frame& frame) override;
    CanScheduleConfig schedule() const override { return sched_; }
    void set_schedule(const CanScheduleConfig& cfg) override;

    /// SocketCAN-specific: direct socket fd access (for advanced use).
    int get_fd() const { return sockfd_; }
};

// ─────────────────────────── CAN FD ───────────────────────────

constexpr const int FD_INIT_FD = -1;
constexpr const int FD_TIMEOUT_SEC = 0;
constexpr const int FD_TIMEOUT_USEC = 1000;
constexpr const int FD_TX_QUEUE_SIZE = 4096;
constexpr const int FD_MAX_RETRY_COUNT = 3;

using LFQueueFD = boost::lockfree::queue<canfd_frame, boost::lockfree::fixed_sized<true>>;

class MotorsSocketCANFD : public MotorsCANFD {
   private:
    std::string interface_;
    int sockfd_ = -1;
    std::atomic<bool> receiving_;
    LFQueueFD tx_queue_;
    std::mutex tx_mutex_;
    std::condition_variable tx_cv_;

    sockaddr_can addr_;
    ifreq if_request_;

    /// Receiving
    std::thread receiver_thread_;
    int  rx_pump();                                    ///< 取空内核队列并分发，返回帧数
    void dispatch(const canfd_frame& frame);           ///< 单帧分发（查表 + 执行回调）
    static void bind_thread_to_core(const std::string& interface, int explicit_cpu, const char* tag);
    CanFdCbkFunc canfd_callback_;       ///< 唯一的接收回调，任何帧都进它
    std::mutex canfd_callback_mutex_;   ///< 保护回调的注册与分发

    /// Transmitting
    std::thread sender_thread_;
    std::atomic<int> send_sleep_us_{0};

    /// §调度（A_Master_Control_2 新增）
    CanScheduleConfig sched_;                       ///< 调度参数（构造时传入）
    std::mutex tx_direct_mutex_;                    ///< DIRECT 模式下行发互斥（多线程同时 send 时保护）

    MotorsSocketCANFD(const std::string& interface);
    MotorsSocketCANFD(const std::string& interface, const CanScheduleConfig& cfg);

    static std::shared_ptr<MotorsSocketCANFD> createInstance(const std::string& interface) {
        return std::shared_ptr<MotorsSocketCANFD>(new MotorsSocketCANFD(interface));
    }
    static std::shared_ptr<MotorsSocketCANFD> createInstance(const std::string& interface,
                                                             const CanScheduleConfig& cfg) {
        return std::shared_ptr<MotorsSocketCANFD>(new MotorsSocketCANFD(interface, cfg));
    }
    static std::unordered_map<std::string, std::shared_ptr<MotorsSocketCANFD>> instances_;

    void open(const std::string& interface);
    void close();

   public:
    MotorsSocketCANFD(const MotorsSocketCANFD&) = delete;
    MotorsSocketCANFD& operator=(const MotorsSocketCANFD&) = delete;
    ~MotorsSocketCANFD() override;

    /// ★把 canX 配成 CAN FD 并 up（fd on + dbitrate + dsample-point）。
    /// 其余语义同 MotorsSocketCAN::configure()。
    static bool configure(const std::string& interface,
                          const CanBusConfig& cfg = CanBusConfig(),
                          std::string* error = nullptr);

    static std::shared_ptr<MotorsSocketCANFD> get(const std::string& interface);
    /// §调度：带配置取实例。同名实例已存在时**沿用已有实例**并更新其调度参数
    /// （因为一根总线上只能有一个 socket，多电机共享）。
    static std::shared_ptr<MotorsSocketCANFD> get(const std::string& interface,
                                                  const CanScheduleConfig& cfg);

    void transmit(const canfd_frame& frame) override;
    void add_canfd_callback(const CanFdCbkFunc& callback) override;
    void clear_canfd_callbacks() override;
    void set_send_sleep(int us) { send_sleep_us_ = us; }

    // ---- §调度（A_Master_Control_2 新增）----
    int  poll() override;                          ///< 处理一次内核里所有就绪的帧
    int  rx_flush() override;                      ///< 同上（别名，语义更直白）
    int  tx_send_now(const canfd_frame& frame) override;   ///< 绕过队列直接写
    CanScheduleConfig schedule() const override { return sched_; }
    void set_schedule(const CanScheduleConfig& cfg) override;

    /// SocketCAN-specific: direct socket fd access (for advanced use).
    int get_fd() const { return sockfd_; }
};
