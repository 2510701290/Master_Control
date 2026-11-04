// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2026 wentywenty
// Copyright (C) 2026 Luo1imasi

/**
 * @file
 * This file implements functions to receive
 * and transmit CAN-FD frames via SocketCAN.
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

// MotorsCANFD static members
std::shared_ptr<MotorsCANFD> MotorsCANFD::get(const std::string& interface, const std::string& backend) {
    ensure_logger();
    if (backend == "socketcan") {
        return MotorsSocketCANFD::get(interface);
    }
    throw std::runtime_error("Unknown CANFD backend: " + backend);
}

// MotorsSocketCANFD static members
std::unordered_map<std::string, std::shared_ptr<MotorsSocketCANFD>> MotorsSocketCANFD::instances_;

std::shared_ptr<MotorsSocketCANFD> MotorsSocketCANFD::get(const std::string& interface) {
    // ★原版 bug 修复：ensure_logger() 原本只在 MotorsCAN(FD)::get(interface, backend)
    //   里调用。直接调 MotorsSocketCANFD::get(iface) 会绕过它，导致 logger_ == nullptr，
    //   于是 open() 出错时 logger_->error(...) 直接段错误。
    ensure_logger();
    if (instances_.find(interface) == instances_.end()) instances_[interface] = createInstance(interface);
    return instances_[interface];
}

std::shared_ptr<MotorsSocketCANFD> MotorsSocketCANFD::get(const std::string& interface,
                                                          const CanScheduleConfig& cfg) {
    ensure_logger();
    if (instances_.find(interface) == instances_.end()) {
        instances_[interface] = createInstance(interface, cfg);
    } else {
        // 一根总线只允许一个 socket：已存在就沿用，只热切换调度参数。
        // 注意 wait_mode 无法在运行中切换线程结构（BUSY_POLL 需要重建 RX 线程），
        // 只有 tx_mode / send_sleep_us 能立刻生效。
        instances_[interface]->set_schedule(cfg);
    }
    return instances_[interface];
}

MotorsSocketCANFD::MotorsSocketCANFD(const std::string& interface)
    : interface_(interface), sockfd_(FD_INIT_FD), receiving_(false), tx_queue_(FD_TX_QUEUE_SIZE) {
    open(interface);
}

MotorsSocketCANFD::MotorsSocketCANFD(const std::string& interface, const CanScheduleConfig& cfg)
    : interface_(interface), sockfd_(FD_INIT_FD), receiving_(false), tx_queue_(FD_TX_QUEUE_SIZE) {
    sched_ = cfg;
    send_sleep_us_ = cfg.send_sleep_us;
    open(interface);
}

MotorsSocketCANFD::~MotorsSocketCANFD() { this->close(); }

void MotorsSocketCANFD::open(const std::string& interface) {
    sockfd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sockfd_ == FD_INIT_FD) {
        logger_->error("Failed to create CAN socket");
        throw std::runtime_error("Failed to create CAN socket");
    }

    int enable_canfd = 1;
    if (setsockopt(sockfd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd, sizeof(enable_canfd)) != 0) {
        logger_->error("Failed to enable CAN-FD support");
        this->close();
        throw std::runtime_error("Failed to enable CAN-FD support");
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
        pthread_setname_np(pthread_self(), "canfd_rx");
        if (sched_.rx_priority > 0) {
            struct sched_param sp{}; sp.sched_priority = sched_.rx_priority;
            if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
                logger_->error("Failed to set realtime priority for CANFD RX thread");
            }
        }

        bind_thread_to_core(interface_, sched_.rx_cpu >= 0 ? sched_.rx_cpu : sched_.cpu, "canfd_rx");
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
            // 忙等：不睡，每圈把内核队列里的帧全部取走。
            // 自己把整颗核吃满（配合 sched_.cpu/rx_cpu 绑到非中断核上收益最大）。
            while (receiving_) { rx_pump(); rt_guard(last_yield); }
            break;
        }
        case CanWaitMode::BLOCKING: {
            // 阻塞读：把 fd 置成阻塞，让内核帮我们睡，收一帧处理一帧。
            int fl = fcntl(sockfd_, F_GETFL, 0);
            if (fl != -1) fcntl(sockfd_, F_SETFL, fl & ~O_NONBLOCK);
            canfd_frame rx_frame;
            while (receiving_) {                 // ← 每圈都检查，保证 close() 能 join 掉
                int len = ::read(sockfd_, &rx_frame, CANFD_MTU);
                if (len > 0) {
                    dispatch(rx_frame);
                } else if (len == 0) {
                    // 对端关闭/无数据
                } else if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
                    logger_->warn("CANFD read error: {}", strerror(errno));
                    break;
                }
                rt_guard(last_yield);
            }
            break;
        }
        case CanWaitMode::SELECT:
        default: {
            // 原版行为：select() 超时（默认 1000us）
            const long to_us = sched_.timeout_us > 0 ? sched_.timeout_us : FD_TIMEOUT_USEC;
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
                    logger_->error("CANFD select error: {}", strerror(errno));
                    break;
                }
                if (sel_ret > 0) rx_pump();
            }
            break;
        }
        }
    });

    // DIRECT 模式：没有 TX 线程，transmit() 在调用者线程里直接写。
    if (sched_.tx_mode == CanTxMode::DIRECT) {
        logger_->info("CANFD {}: tx_mode=DIRECT (no canfd_tx thread)", interface);
        return;
    }

    sender_thread_ = std::thread([this]() {
        pthread_setname_np(pthread_self(), "canfd_tx");
        if (sched_.tx_priority > 0) {
            struct sched_param sp{}; sp.sched_priority = sched_.tx_priority;
            if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
                logger_->error("Failed to set realtime priority for CANFD TX thread");
            }
        }

        bind_thread_to_core(interface_, sched_.tx_cpu >= 0 ? sched_.tx_cpu : sched_.cpu, "canfd_tx");

        canfd_frame tx_frame;
        int count = 0;
        while (receiving_) {
            {
                std::unique_lock<std::mutex> lock(tx_mutex_);
                tx_cv_.wait(lock, [this]() { return !tx_queue_.empty() || !receiving_; });
                if (!receiving_) break;
                if (!tx_queue_.pop(tx_frame)) continue;
            }
            ssize_t written;
            while ((written = ::write(sockfd_, &tx_frame, sizeof(canfd_frame))) < 0 &&
                   count < FD_MAX_RETRY_COUNT) {
                count += 1;
                std::this_thread::sleep_for(std::chrono::microseconds(1000));
            }
            if (written < 0) {
                logger_->error("Failed to transmit CAN-FD frame");
            } else if (send_sleep_us_ > 0) {
                std::this_thread::sleep_for(std::chrono::microseconds(send_sleep_us_));
            }
            count = 0;
        }
    });
}

void MotorsSocketCANFD::close() {
    {
        std::lock_guard<std::mutex> lock(tx_mutex_);
        receiving_ = false;
    }
    tx_cv_.notify_all();
    if (receiver_thread_.joinable()) receiver_thread_.join();
    if (sender_thread_.joinable()) sender_thread_.join();

    if (sockfd_ != FD_INIT_FD) {
        if (::close(sockfd_) < 0) {
            if (logger_) logger_->warn("Failed to close socket {}: {}", interface_, strerror(errno));
        } else {
            if (logger_) logger_->info("CAN-FD interface {} closed successfully.", interface_);
        }
    }
    sockfd_ = FD_INIT_FD;
}

void MotorsSocketCANFD::transmit(const canfd_frame &frame) {
    //
    // §调度（A_Master_Control_2 新增）
    //   QUEUE  = 原版行为：进 lockfree 队列 + 唤醒 canfd_tx 线程（延迟被藏起来）
    //   DIRECT = 调用者线程直接 ::write()（延迟可观测，但会占住调用者）
    //
    // 注意：DIRECT 模式下 tx_send_now() 走同一把 tx_direct_mutex_，
    //       所以多个电机/多个线程同时 send 是安全的，只是会串行化。
    //
    if (sched_.tx_mode == CanTxMode::DIRECT) {
        if (tx_send_now(frame) < 0) {
            logger_->error("CAN-FD direct transmit failed on {} for frame 0x{:X}: {}",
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
        logger_->error("CAN-FD transmit queue on {} is full; dropping frame 0x{:X}",
                       interface_, frame.can_id);
        return;
    }
    tx_cv_.notify_one();
}

void MotorsSocketCANFD::add_canfd_callback(const CanFdCbkFunc& callback) {
    std::lock_guard<std::mutex> lock(canfd_callback_mutex_);
    canfd_callback_ = callback;
}

void MotorsSocketCANFD::clear_canfd_callbacks() {
    std::lock_guard<std::mutex> lock(canfd_callback_mutex_);
    canfd_callback_ = nullptr;
}

// ============================================================================
//  §调度实现（A_Master_Control_2 新增）
// ============================================================================

void MotorsSocketCANFD::bind_thread_to_core(const std::string& interface, int explicit_cpu,
                                            const char* tag) {
    int cpu_id = -1;
    if (explicit_cpu >= 0) {
        cpu_id = explicit_cpu;                      // 显式指定优先
    } else {
        // 原版逻辑：port_num % little_cores
        int total_cores = static_cast<int>(std::thread::hardware_concurrency());
        if (total_cores <= 0) total_cores = 4;
        const int little_cores = total_cores > 1 ? total_cores / 2 : 1;
        char last_char = interface.empty() ? '0' : interface.back();
        if (isdigit(static_cast<unsigned char>(last_char))) {
            cpu_id = (last_char - '0') % little_cores;
        } else {
            cpu_id = 0;
        }
    }
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(cpu_id, &cpuset);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0) {
        logger_->error("Failed to bind {} thread to Core {}", tag, cpu_id);
    }
}

/// 把内核队列里当前所有就绪的帧取空并分发（非阻塞）。返回处理的帧数。
int MotorsSocketCANFD::rx_pump() {
    canfd_frame rx_frame;
    int n = 0;
    while (true) {
        int len = ::read(sockfd_, &rx_frame, CANFD_MTU);
        if (len < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            if (errno == EINTR) continue;
            logger_->warn("CANFD read error: {}", strerror(errno));
            break;
        }
        if (len == 0) break;
        dispatch(rx_frame);
        ++n;
    }
    return n;
}

/// 单帧分发：取回调副本后立刻放锁，所有帧都进同一个回调。
void MotorsSocketCANFD::dispatch(const canfd_frame& frame) {
    CanFdCbkFunc cb;
    {
        std::lock_guard<std::mutex> lock(canfd_callback_mutex_);
        cb = canfd_callback_;
    }
    if (cb) cb(frame);
}

int MotorsSocketCANFD::poll() { return rx_pump(); }
int MotorsSocketCANFD::rx_flush() { return rx_pump(); }

/// 绕过队列直接写。成功返回 0，失败返回 -errno。
/// BUSY_POLL/DIRECT 组合下，这是最短的一条发送路径。
int MotorsSocketCANFD::tx_send_now(const canfd_frame& frame) {
    if (sockfd_ == FD_INIT_FD) return -EBADF;
    std::lock_guard<std::mutex> lock(tx_direct_mutex_);
    int retry = 0;
    ssize_t written;
    while ((written = ::write(sockfd_, &frame, sizeof(canfd_frame))) < 0) {
        const int e = errno;
        if (e == EINTR) continue;
        if ((e == EAGAIN || e == EWOULDBLOCK || e == ENOBUFS) && retry < FD_MAX_RETRY_COUNT) {
            ++retry;
            // 低延迟场景下不做 1ms 睡眠重试：直接让调用者看到 EAGAIN，
            // 由调度方决定是否退避（这样最坏情况是可观测的）。
            return -e;
        }
        return -e;
    }
    (void)written;
    if (send_sleep_us_ > 0) std::this_thread::sleep_for(std::chrono::microseconds(send_sleep_us_));
    return 0;
}

void MotorsSocketCANFD::set_schedule(const CanScheduleConfig& cfg) {
    // 热切换：只允许改运行中能安全改的项
    //   - send_sleep_us 立刻生效
    //   - tx_mode 立刻生效（DIRECT 不需要 TX 线程；若从 DIRECT 切回 QUEUE，
    //     而线程在 DIRECT 模式下没起，这里会告警而不是静默失败）
    //   - timeout_us 立刻生效（RX 线程每圈读 sched_）
    //   - wait_mode / cpu / priority 需要重建线程，不在这里改
    send_sleep_us_ = cfg.send_sleep_us;
    sched_.send_sleep_us = cfg.send_sleep_us;
    sched_.timeout_us = cfg.timeout_us;

    if (cfg.wait_mode != sched_.wait_mode) {
        logger_->warn("CANFD {}: wait_mode change ({} -> {}) requires reopening the bus; ignored",
                      interface_, static_cast<int>(sched_.wait_mode), static_cast<int>(cfg.wait_mode));
    }
    if (cfg.tx_mode != sched_.tx_mode) {
        if (cfg.tx_mode == CanTxMode::DIRECT) {
            sched_.tx_mode = CanTxMode::DIRECT;
            logger_->info("CANFD {}: switched to DIRECT tx (queued frames may be dropped)", interface_);
        } else if (sender_thread_.joinable()) {
            sched_.tx_mode = CanTxMode::QUEUE;
            logger_->info("CANFD {}: switched back to QUEUE tx", interface_);
        } else {
            logger_->error("CANFD {}: cannot switch to QUEUE tx - sender thread was never started "
                           "(bus opened in DIRECT mode); reopen the bus", interface_);
        }
    }
}

// ════════════════════════════════════════════════════════════════════════════
//  §总线配置：把 `ip link set ... type can fd on ...` 三条命令做进类里
// ════════════════════════════════════════════════════════════════════════════
//  外部程序只写一行：
//      MotorsSocketCANFD::configure("can2");    // 仲裁 1M / 数据 5M / 采样点 0.8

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

bool MotorsSocketCANFD::configure(const std::string& interface, const CanBusConfig& cfg,
                                  std::string* error) {
    if (interface.empty()) {
        if (error) *error = "interface 为空";
        return false;
    }
    const std::string ip = pick_ip();

    std::string type = "link set " + interface + " type can fd on";
    if (cfg.loopback) type += " loopback on";
    if (cfg.listen_only) type += " listen-only on";
    type += " bitrate " + std::to_string(cfg.bitrate);
    type += " dbitrate " + std::to_string(cfg.dbitrate);
    if (!cfg.loopback) {
        const std::string sp = fmt_point(cfg.sample_point);
        if (!sp.empty()) type += " sample-point " + sp;
        const std::string dsp = fmt_point(cfg.dsample_point);
        if (!dsp.empty()) type += " dsample-point " + dsp;
    }

    const std::string cmds[] = {
        ip + " link set " + interface + " down",
        ip + " " + type,
        ip + " link set " + interface + " txqueuelen " +
            std::to_string(cfg.txqueuelen) + " up",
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
