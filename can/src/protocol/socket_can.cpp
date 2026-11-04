// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2025-2026 Luo1imasi
// Copyright (C) 2026 wentywenty

/**
 * @file
 * This file implements functions to receive
 * and transmit CAN frames via SocketCAN.
 */

#include "protocol/can.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sys/wait.h>
#include <unistd.h>
#include <chrono>
#include <ctime>
#include <cctype>

#include <spdlog/sinks/stdout_color_sinks.h>

// MotorsCAN static members
std::shared_ptr<MotorsCAN> MotorsCAN::get(const std::string& interface, const std::string& backend) {
    ensure_logger();
    if (backend == "socketcan") {
        return MotorsSocketCAN::get(interface);
    }
    throw std::runtime_error("Unknown CAN backend: " + backend);
}

// MotorsSocketCAN static members
std::unordered_map<std::string, std::shared_ptr<MotorsSocketCAN>> MotorsSocketCAN::instances_;

std::shared_ptr<MotorsSocketCAN> MotorsSocketCAN::get(const std::string& interface) {
    // ★原版 bug 修复：ensure_logger() 原本只在 MotorsCAN(FD)::get(interface, backend)
    //   里调用。直接调 MotorsSocketCAN::get(iface) 会绕过它，导致 logger_ == nullptr，
    //   于是 open() 出错时 logger_->error(...) 直接段错误。
    ensure_logger();
    if (instances_.find(interface) == instances_.end()) instances_[interface] = createInstance(interface);
    return instances_[interface];
}

std::shared_ptr<MotorsSocketCAN> MotorsSocketCAN::get(const std::string& interface,
                                                      const CanScheduleConfig& cfg) {
    ensure_logger();
    if (instances_.find(interface) == instances_.end()) {
        instances_[interface] = createInstance(interface, cfg);
    } else {
        instances_[interface]->set_schedule(cfg);   // 同总线复用，只热切换调度参数
    }
    return instances_[interface];
}

MotorsSocketCAN::MotorsSocketCAN(const std::string& interface)
    : interface_(interface), sockfd_(INIT_FD), receiving_(false), tx_queue_(TX_QUEUE_SIZE) {
    open(interface);
}

MotorsSocketCAN::MotorsSocketCAN(const std::string& interface, const CanScheduleConfig& cfg)
    : interface_(interface), sockfd_(INIT_FD), receiving_(false), tx_queue_(TX_QUEUE_SIZE) {
    sched_ = cfg;
    send_sleep_us_ = cfg.send_sleep_us;
    open(interface);
}

MotorsSocketCAN::~MotorsSocketCAN() { this->close(); }

void MotorsSocketCAN::open(const std::string& interface) {
    sockfd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sockfd_ == INIT_FD) {
        logger_->error("Failed to create CAN socket");
        throw std::runtime_error("Failed to create CAN socket");
    }

    int bufsize = 1024 * 1024;  // 1MB
    setsockopt(sockfd_, SOL_SOCKET, SO_SNDBUF, &bufsize, sizeof(bufsize));

    strncpy(if_request_.ifr_name, interface.c_str(), IFNAMSIZ);
    if (ioctl(sockfd_, SIOCGIFINDEX, &if_request_) == -1) {
        logger_->error("Unable to detect CAN interface {}", interface);

        this->close();
        throw std::runtime_error("Unable to detect CAN interface " + interface);
    }

    // Bind the socket to the network interface
    addr_.can_family = AF_CAN;
    addr_.can_ifindex = if_request_.ifr_ifindex;
    int rc = ::bind(sockfd_, reinterpret_cast<struct sockaddr *>(&addr_), sizeof(addr_));
    if (rc == -1) {
        logger_->error("Failed to bind socket to network interface {}", interface);
        this->close();
        throw std::runtime_error("Failed to bind socket to network interface " + interface);
    }

    int flags = fcntl(sockfd_, F_GETFL, 0);
    if (flags == -1) {
        logger_->error("Failed to get socket flags");
        this->close();
        throw std::runtime_error("Failed to get socket flags");
    }
    if (fcntl(sockfd_, F_SETFL, flags | O_NONBLOCK) == -1) {
        logger_->error("Failed to set socket to non-blocking");
        this->close();
        throw std::runtime_error("Failed to set socket to non-blocking");
    }

    receiving_ = true;
    receiver_thread_ = std::thread([this]() {
        pthread_setname_np(pthread_self(), "can_rx");
        if (sched_.rx_priority > 0) {
            struct sched_param sp{}; sp.sched_priority = sched_.rx_priority;
            if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
                logger_->error("Failed to set realtime priority for CAN RX thread");
            }
        }
        bind_thread_to_core(interface_, sched_.rx_cpu >= 0 ? sched_.rx_cpu : sched_.cpu, "can_rx");


        // ── RLIMIT_RTTIME 保护 ────────────────────────────────────────────
        // 见 can_iso.hpp 里 CanScheduleConfig::rt_budget_us 的注释：
        // RT 线程连续 200ms 不阻塞会被内核 SIGKILL（不是变慢，是直接被杀）。
        auto rt_guard = [this](std::chrono::steady_clock::time_point& last) {
            if (sched_.rt_budget_us <= 0) return;
            const auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::microseconds>(now - last).count()
                < sched_.rt_budget_us) return;
            const long ns = static_cast<long>(sched_.rt_yield_us) * 1000L;
            struct timespec ts { 0, ns > 0 ? ns : 1000L };
            ::nanosleep(&ts, nullptr);
            last = std::chrono::steady_clock::now();
        };
        auto last_yield = std::chrono::steady_clock::now();

        switch (sched_.wait_mode) {
        case CanWaitMode::BUSY_POLL: {
            while (receiving_) { rx_pump(); rt_guard(last_yield); }          // 忙等：吃掉整颗核，延迟最低
            break;
        }
        case CanWaitMode::BLOCKING: {
            // 阻塞读：把 fd 置成阻塞，让内核帮我们睡，收一帧处理一帧。
            int fl = fcntl(sockfd_, F_GETFL, 0);
            if (fl != -1) fcntl(sockfd_, F_SETFL, fl & ~O_NONBLOCK);
            can_frame rx_frame;
            while (receiving_) {                 // ← 每圈都检查，保证 close() 能 join 掉
                int len = ::read(sockfd_, &rx_frame, CAN_MTU);
                if (len > 0) {
                    dispatch(rx_frame);
                } else if (len == 0) {
                    // 对端关闭/无数据
                } else if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
                    logger_->warn("CAN read error: {}", strerror(errno));
                    break;
                }
                rt_guard(last_yield);
            }
            break;
        }
        case CanWaitMode::SELECT:
        default: {
            const long to_us = sched_.timeout_us > 0 ? sched_.timeout_us : TIMEOUT_USEC;
            fd_set descriptors;
            int maxfd = sockfd_;
            struct timeval timeout;
            while (receiving_) {
                FD_ZERO(&descriptors);
                FD_SET(sockfd_, &descriptors);
                timeout.tv_sec  = to_us / 1000000;
                timeout.tv_usec = to_us % 1000000;
                int sel_ret = ::select(maxfd + 1, &descriptors, NULL, NULL, &timeout);
                if (sel_ret < 0) {
                    if (errno == EINTR) continue;
                    logger_->error("CAN select error: {}", strerror(errno));
                    break;
                }
                if (sel_ret > 0) rx_pump();
            }
            break;
        }
        }
    });

    if (sched_.tx_mode == CanTxMode::DIRECT) {
        logger_->info("CAN {}: tx_mode=DIRECT (no can_tx thread)", interface);
        return;
    }

    sender_thread_ = std::thread([this]() {
        pthread_setname_np(pthread_self(), "can_tx");
        if (sched_.tx_priority > 0) {
            struct sched_param sp{}; sp.sched_priority = sched_.tx_priority;
            if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
                logger_->error("Failed to set realtime priority for CAN TX thread");
            }
        }
        bind_thread_to_core(interface_, sched_.tx_cpu >= 0 ? sched_.tx_cpu : sched_.cpu, "can_tx");

        can_frame tx_frame;
        int count = 0;
        while (receiving_) {
            {
                std::unique_lock<std::mutex> lock(tx_mutex_);
                tx_cv_.wait(lock, [this]() { return !tx_queue_.empty() || !receiving_; });
                if (!receiving_) break;
                if (!tx_queue_.pop(tx_frame)) continue;
            }
            ssize_t written;
            while ((written = ::write(sockfd_, &tx_frame, sizeof(can_frame))) < 0 &&
                   count < MAX_RETRY_COUNT) {
                count += 1;
                std::this_thread::sleep_for(std::chrono::microseconds(1000));
            }
            if (written < 0) {
                logger_->error("Failed to transmit CAN frame");
            } else if (send_sleep_us_ > 0) {
                std::this_thread::sleep_for(std::chrono::microseconds(send_sleep_us_));
            }
            count = 0;
        }
    });
}

void MotorsSocketCAN::close() {
    {
        std::lock_guard<std::mutex> lock(tx_mutex_);
        receiving_ = false;
    }
    tx_cv_.notify_all();
    if (receiver_thread_.joinable()) receiver_thread_.join();
    if (sender_thread_.joinable()) sender_thread_.join();

    if (sockfd_ != INIT_FD) {
        if (::close(sockfd_) < 0) {
            if (logger_) logger_->warn("Failed to close socket {}: {}", interface_, strerror(errno));
        } else {
            if (logger_) logger_->info("CAN interface {} closed successfully.", interface_);
        }
    }
    sockfd_ = INIT_FD;
}

void MotorsSocketCAN::transmit(const can_frame &frame) {
    // §调度：DIRECT = 调用者线程直接写；QUEUE = 原版行为（进队列 + 唤醒 can_tx）
    if (sched_.tx_mode == CanTxMode::DIRECT) {
        if (tx_send_now(frame) < 0) {
            logger_->error("CAN direct transmit failed on {} for frame 0x{:X}: {}",
                           interface_, frame.can_id, strerror(errno));
        }
        return;
    }

    bool queued = false;
    {
        std::lock_guard<std::mutex> lock(tx_mutex_);
        if (!receiving_) {
            logger_->error("Unable to transmit: Socket not open");
            return;
        }
        queued = tx_queue_.bounded_push(frame);
    }
    if (!queued) {
        logger_->error("CAN transmit queue on {} is full; dropping frame 0x{:X}",
                       interface_, frame.can_id);
        return;
    }
    tx_cv_.notify_one();
}

void MotorsSocketCAN::add_can_callback(const CanCbkFunc& callback) {
    std::lock_guard<std::mutex> lock(can_callback_mutex_);
    can_callback_ = callback;
}

void MotorsSocketCAN::clear_can_callbacks() {
    std::lock_guard<std::mutex> lock(can_callback_mutex_);
    can_callback_ = nullptr;
}

// ============================================================================
//  §调度实现（A_Master_Control_2 新增）
// ============================================================================

void MotorsSocketCAN::bind_thread_to_core(const std::string& interface, int explicit_cpu,
                                          const char* tag) {
    int cpu_id;
    if (explicit_cpu >= 0) {
        cpu_id = explicit_cpu;
    } else {
        int total_cores = static_cast<int>(std::thread::hardware_concurrency());
        if (total_cores <= 0) total_cores = 4;
        const int little_cores = total_cores > 1 ? total_cores / 2 : 1;
        char last_char = interface.empty() ? '0' : interface.back();
        cpu_id = isdigit(static_cast<unsigned char>(last_char))
                     ? (last_char - '0') % little_cores
                     : 0;
    }
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(cpu_id, &cpuset);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0) {
        logger_->error("Failed to bind {} thread to Core {}", tag, cpu_id);
    }
}

int MotorsSocketCAN::rx_pump() {
    can_frame rx_frame;
    int n = 0;
    while (true) {
        int len = ::read(sockfd_, &rx_frame, CAN_MTU);
        if (len < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            if (errno == EINTR) continue;
            logger_->warn("CAN read error: {}", strerror(errno));
            break;
        }
        if (len == 0) break;
        dispatch(rx_frame);
        ++n;
    }
    return n;
}

void MotorsSocketCAN::dispatch(const can_frame& frame) {
    // 只有一个回调：取一份副本后立刻放锁，避免用户回调里再调库造成自锁。
    // 无捕获/单指针捕获的 std::function 走小对象优化，这里不产生堆分配。
    CanCbkFunc cb;
    {
        std::lock_guard<std::mutex> lock(can_callback_mutex_);
        cb = can_callback_;
    }
    if (cb) cb(frame);
}

int MotorsSocketCAN::poll() { return rx_pump(); }
int MotorsSocketCAN::rx_flush() { return rx_pump(); }

int MotorsSocketCAN::tx_send_now(const can_frame& frame) {
    if (sockfd_ == INIT_FD) return -EBADF;
    std::lock_guard<std::mutex> lock(tx_direct_mutex_);
    while (true) {
        ssize_t written = ::write(sockfd_, &frame, sizeof(can_frame));
        if (written >= 0) break;
        const int e = errno;
        if (e == EINTR) continue;
        // 不做 1ms 睡眠重试：把 EAGAIN 原样抛给调用者，最坏情况可观测
        return -e;
    }
    if (send_sleep_us_ > 0) std::this_thread::sleep_for(std::chrono::microseconds(send_sleep_us_));
    return 0;
}

void MotorsSocketCAN::set_schedule(const CanScheduleConfig& cfg) {
    send_sleep_us_ = cfg.send_sleep_us;
    sched_.send_sleep_us = cfg.send_sleep_us;
    sched_.timeout_us = cfg.timeout_us;
    if (cfg.wait_mode != sched_.wait_mode) {
        logger_->warn("CAN {}: wait_mode change requires reopening the bus; ignored", interface_);
    }
    if (cfg.tx_mode != sched_.tx_mode) {
        if (cfg.tx_mode == CanTxMode::DIRECT) {
            sched_.tx_mode = CanTxMode::DIRECT;
            logger_->info("CAN {}: switched to DIRECT tx (queued frames may be dropped)", interface_);
        } else if (sender_thread_.joinable()) {
            sched_.tx_mode = CanTxMode::QUEUE;
            logger_->info("CAN {}: switched back to QUEUE tx", interface_);
        } else {
            logger_->error("CAN {}: cannot switch to QUEUE tx - no sender thread; reopen the bus",
                           interface_);
        }
    }
}

// ════════════════════════════════════════════════════════════════════════════
//  §总线配置：把 `ip link set ...` 三条命令做进类里
// ════════════════════════════════════════════════════════════════════════════
//  外部程序只写一行：
//      MotorsSocketCAN::configure("can1");                       // 默认 1M / 0.8
//      MotorsSocketCAN::configure("can1", {.bitrate = ...});      // C++20 指定初始化
//  想自己配就把这条语句删掉，自己 `ip link set` 完再 get() —— 库不会偷偷执行任何命令。

namespace {

/// 找可用的 ip：PATH 里能搜到就用裸 "ip"，否则试标准目录
/// （非 root 的 PATH 里通常没有 /usr/sbin，直接 exec "ip" 会 command not found）。
const char* pick_ip() {
    static const std::string cached = [] {
        if (const char* env = std::getenv("PATH")) {
            std::string s(env);
            std::size_t b = 0;
            while (b <= s.size()) {
                const std::size_t e = s.find(':', b);
                const std::string dir = s.substr(b, e == std::string::npos ? std::string::npos : e - b);
                if (!dir.empty() && ::access((dir + "/ip").c_str(), X_OK) == 0) return std::string("ip");
                if (e == std::string::npos) break;
                b = e + 1;
            }
        }
        for (const char* p : {"/usr/sbin/ip", "/sbin/ip", "/usr/bin/ip", "/bin/ip"}) {
            if (::access(p, X_OK) == 0) return std::string(p);
        }
        return std::string("ip");
    }();
    return cached.c_str();
}

/// 跑一条命令（经 /bin/sh），把 stdout+stderr 一起收进 *out。返回退出码。
int run_cmd(const std::string& cmd, std::string* out) {
    out->clear();
    std::FILE* pipe = ::popen((cmd + " 2>&1").c_str(), "r");
    if (pipe == nullptr) {
        *out = std::strerror(errno);
        return -1;
    }
    char buf[256];
    while (std::fgets(buf, sizeof buf, pipe) != nullptr) out->append(buf);
    const int rc = ::pclose(pipe);
    if (rc == -1) return -1;
    return WIFEXITED(rc) ? WEXITSTATUS(rc) : -2;
}

/// 采样点格式化：0.8 -> "0.8"，0.875 -> "0.875"；<=0 或 >1 返回空串（不传该参数）。
std::string fmt_point(double v) {
    if (v <= 0.0 || v > 1.0) return std::string();
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.6f", v);
    std::string s(buf);
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    return s;
}

}  // namespace

bool MotorsSocketCAN::configure(const std::string& interface, const CanBusConfig& cfg,
                                std::string* error) {
    if (interface.empty()) {
        if (error) *error = "interface 为空";
        return false;
    }
    const std::string ip = pick_ip();

    std::string type = "link set " + interface + " type can";
    if (cfg.loopback) type += " loopback on";
    if (cfg.listen_only) type += " listen-only on";
    type += " bitrate " + std::to_string(cfg.bitrate);
    // 回环不看采样点（总线上没有别的节点），传了可能被内核拒绝。
    if (!cfg.loopback) {
        const std::string sp = fmt_point(cfg.sample_point);
        if (!sp.empty()) type += " sample-point " + sp;
    }

    const std::string cmds[] = {
        ip + " link set " + interface + " down",                  // 参数只能在 down 时改
        ip + " " + type,                                           // 模式 + 波特率
        ip + " link set " + interface + " txqueuelen " +
            std::to_string(cfg.txqueuelen) + " up",                // 队列长度 + up
    };

    for (const auto& cmd : cmds) {
        std::string out;
        const int rc = run_cmd(cmd, &out);
        if (rc != 0) {
            if (error) {
                *error = cmd + "\n";
                *error += out.empty() ? ("exit code " + std::to_string(rc)) : out;
            }
            return false;
        }
    }
    return true;
}
