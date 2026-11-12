#ifndef DM_ARM_RTUTIL_HPP
#define DM_ARM_RTUTIL_HPP

#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#include <sys/syscall.h>
#include <sys/prctl.h>
#include <sys/mman.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <thread>

// glibc 用的是自己的 struct sched_param，所以不能 include <linux/sched/types.h>
// （那个头会再定义一次 struct sched_param，直接冲突）。这里只补 sched_attr。
struct sched_attr {
    std::uint32_t size;
    std::uint32_t sched_policy;
    std::uint64_t sched_flags;
    std::int32_t  sched_nice;
    std::uint32_t sched_priority;
    std::uint64_t sched_runtime;
    std::uint64_t sched_deadline;
    std::uint64_t sched_period;                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                             
};

#ifndef SCHED_DEADLINE
#  define SCHED_DEADLINE 6
#endif

namespace rtutil {

inline bool set_affinity(int cpu)
{
    if (cpu < 0)
        return true;

    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);

    const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    if (rc != 0)
    {
        cpu_set_t now;
        CPU_ZERO(&now);
        sched_getaffinity(0, sizeof(now), &now);

        std::fprintf(stderr, "[rt] 绑核 CPU%d 失败 rc=%d(%s)，本线程实际允许:",
                     cpu, rc, std::strerror(rc));
        for (int i = 0; i < CPU_SETSIZE; ++i)
            if (CPU_ISSET(i, &now))
                std::fprintf(stderr, " %d", i);
        std::fprintf(stderr, "\n");
        return false;
    }
    return true;
}

// 把当前线程设成 SCHED_FIFO + 绑核。失败一般是没权限（非 root / 无 CAP_SYS_NICE）
inline bool thread_to_rt(int prio, int cpu = -1)
{
    if (prio < 1 || prio > 99)
    {
        std::fprintf(stderr, "[rt] 非法优先级 %d（1..99）\n", prio);
        return false;
    }

    if (!set_affinity(cpu))
        return false;

    sched_param sp{};
    sp.sched_priority = prio;
    const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0)
    {
        std::fprintf(stderr, "[rt] SCHED_FIFO %d 失败: %s\n", prio, std::strerror(rc));
        return false;
    }
    return set_affinity(cpu);
}

// SCHED_DEADLINE：每个 period 给 runtime 的 CPU 预算，超了自动让出（不饿死 CFS）
//   约束：0 < runtime <= deadline <= period；否则内核返回 EINVAL
inline bool set_deadline(unsigned long long runtime_ns,
                         unsigned long long period_ns,
                         int cpu = -1)
{
    if (runtime_ns == 0 || runtime_ns > period_ns)
    {
        std::fprintf(stderr, "[rt] 非法 deadline 参数: runtime=%llu period=%llu\n",
                     runtime_ns, period_ns);
        return false;
    }

    // ★ 顺序很重要：此时还是 SCHED_OTHER，改亲和性不会触发
    //   dl_task_check_affinity()，也就不会返回 EBUSY(16)
    if (!set_affinity(cpu))
        return false;

    sched_attr a{};
    a.size           = sizeof(a);
    a.sched_policy   = SCHED_DEADLINE;
    a.sched_runtime  = runtime_ns;
    a.sched_deadline = period_ns;
    a.sched_period   = period_ns;

    if (syscall(SYS_sched_setattr, 0, &a, 0) != 0)
    {
        const int e = errno;
        std::fprintf(stderr,
            "[rt] SCHED_DEADLINE 失败: errno=%d(%s)\n"
            "     提示: DL 需要 CAP_SYS_NICE；另外本机(kernel 6.8 / 大小核)"
            "在把亲和性限制到 CPU 子集后申请 DL 会返回 EPERM，\n"
            "     这种情况请改用 SCHED_FIFO（见 set_realtime()）。\n",
            e, std::strerror(e));
        return false;
    }
    return true;
}

// 返回实际生效的调度策略
enum : int {
    PolicyCfs      = 0,   // SCHED_OTHER，没设成功
    PolicyFifo     = 1,   // SCHED_FIFO
    PolicyDeadline = 6,   // SCHED_DEADLINE
};

inline const char* policy_name(int policy)
{
    switch (policy)
    {
        case PolicyFifo:     return "SCHED_FIFO";
        case PolicyDeadline: return "SCHED_DEADLINE";
        default:             return "SCHED_OTHER";
    }
}

// ★ 一站式：先绑核 → 尝试 SCHED_DEADLINE → 失败自动回退 SCHED_FIFO。
//   顺序不能反：对已经是 DL 的任务改亲和性会被内核拒绝（EBUSY）。
//   返回实际生效的策略；PolicyCfs 表示两条路都失败。
//   注意：如果 cpu >= 0（绑到子集），本机 kernel 6.8 上 DL 必然 EPERM，
//        会直接回退到 FIFO —— 这是预期行为，不是 bug。
inline int set_realtime(unsigned long long runtime_ns,
                        unsigned long long period_ns,
                        int fifo_prio = 40,
                        int cpu = -1)
{
    if (!set_affinity(cpu))
        return PolicyCfs;

    if (set_deadline(runtime_ns, period_ns, -1))   // 亲和性已设好，这里传 -1
        return PolicyDeadline;

    std::fprintf(stderr,
        "[rt] SCHED_DEADLINE 不可用 → 回退 SCHED_FIFO %d"
        "（DL + 非全核亲和性在 kernel 6.8 上返回 EPERM）\n", fifo_prio);

    if (thread_to_rt(fifo_prio, -1))
        return PolicyFifo;

    return PolicyCfs;
}

// ─────────────────────── 实时线程前置（一次性设置） ───────────────────────

// 自旋等待用：x86 是 PAUSE，ARM 是 YIELD，其它退化成编译器屏障
inline void cpu_relax() noexcept
{
#if defined(__i386__) || defined(__x86_64__)
    __builtin_ia32_pause();
#elif defined(__aarch64__) || defined(__arm__)
    asm volatile("yield" ::: "memory");
#else
    std::atomic_signal_fence(std::memory_order_seq_cst);
#endif
}

// ★ 一站式：线程命名 → 收紧 timerslack(1ns) → 锁内存 → 调度策略 + 绑核。
//   等价于原来各 TimerNode 里手写的那四行；返回实际生效的调度策略。
//   注意：mlockall 是"进程级"的（对整个进程生效、且不可单独解锁某个线程），
//        只适合这种独占的机器人进程。
inline int setup_rt_thread(const char* name,
                           unsigned long long runtime_ns,
                           unsigned long long period_ns,
                           int fifo_prio = 40,
                           int cpu = -1)
{
    if (name && *name)
        pthread_setname_np(pthread_self(), name);

    // 别让内核把唤醒时刻"合并"到下一个 tick 上（否则 sleep_until 精度掉到 tick 级）
    prctl(PR_SET_TIMERSLACK, 1UL, 0, 0, 0);

    // 防止运行中缺页：第一次触碰堆/栈页会引入几十~上百 us 抖动
    mlockall(MCL_CURRENT | MCL_FUTURE);

    return set_realtime(runtime_ns, period_ns, fifo_prio, cpu);
}

// ───────────────────────── 周期节拍（时间管理） ─────────────────────────

// 周期循环的抖动统计（单位 ns；late > 0 表示醒晚了，< 0 表示提前醒）
struct LatencyStats
{
    std::int64_t  min_ns = 0;
    std::int64_t  max_ns = 0;
    std::int64_t  sum_ns = 0;
    std::uint64_t count  = 0;

    double mean_ns() const noexcept
    {
        return count ? static_cast<double>(sum_ns) / static_cast<double>(count) : 0.0;
    }
};

// 周期节拍器：绝对时间累加（next += period），避免 sleep(period) 的漂移累积。
//   用法：
//       rtutil::PeriodicLoop tick(std::chrono::nanoseconds(166'666),
//                                 std::chrono::microseconds(60), &g_tx_skip);
//       while (running) {
//           tick.wait_next();        // 阻塞到下一个节拍点（顺便记抖动）
//           ...干活...
//       }
//   wait_next() 内部按顺序做：
//     ① 上一轮严重超时（落后一整拍以上）→ 对齐到 now+period 并记一次 skip，不补发；
//     ② sleep_until(下一拍 - spin_lead)，先把大头睡掉（省 CPU）；
//     ③ 剩下 spin_lead 用 PAUSE 自旋，精确卡在节拍点上；
//     ④ 采样迟到量，累计 min/max/sum/n，返回该值（ns）。
class PeriodicLoop
{
public:
    using Clock = std::chrono::steady_clock;

    explicit PeriodicLoop(std::chrono::nanoseconds period = std::chrono::nanoseconds(200'000),
                          std::chrono::nanoseconds spin_lead = std::chrono::microseconds(60),
                          std::atomic<std::uint32_t>* skip_cnt = nullptr) noexcept
        : period_(period),
          spin_lead_(spin_lead),
          skip_cnt_(skip_cnt),
          next_(Clock::now() + period) {}

    // 阻塞到下一个节拍点；返回本次迟到量（ns，负值=提前醒）
    std::int64_t wait_next() noexcept
    {
        auto now = Clock::now();

        // ① 上一轮 body 把时间吃超了（被抢占 / 卡在驱动里）→ 别连发，重新对齐
        if (now - next_ > period_)
        {
            if (skip_cnt_)
                skip_cnt_->fetch_add(1, std::memory_order_relaxed);
            next_ = now + period_;
        }

        // ② 先睡到"到点前 spin_lead"，③ 剩下的自旋等，保证唤醒精度
        std::this_thread::sleep_until(next_ - spin_lead_);
        while (Clock::now() < next_)
            cpu_relax();

        // ④ 在理论节拍点上采样抖动
        now = Clock::now();
        const std::int64_t late =
            std::chrono::duration_cast<std::chrono::nanoseconds>(now - next_).count();

        if (n_ == 0 || late < min_) min_ = late;
        if (n_ == 0 || late > max_) max_ = late;
        sum_ += late;
        ++n_;

        next_ += period_;
        return late;
    }

    LatencyStats stats() const noexcept
    {
        LatencyStats s;
        s.min_ns = min_;
        s.max_ns = max_;
        s.sum_ns = sum_;
        s.count  = n_;
        return s;
    }

    void reset_stats() noexcept
    {
        min_ = max_ = sum_ = 0;
        n_   = 0;
    }

    // 退出前打一行抖动汇总（us）
    void dump(const char* tag = "periodic") const noexcept
    {
        if (n_ == 0)
            return;
        constexpr double to_us = 1e-3;
        std::fprintf(stderr,
                     "[rt] %s: n=%llu late min/mean/max = %.1f / %.1f / %.1f us\n",
                     tag,
                     static_cast<unsigned long long>(n_),
                     static_cast<double>(min_) * to_us,
                     static_cast<double>(sum_) * to_us / static_cast<double>(n_),
                     static_cast<double>(max_) * to_us);
    }

    std::chrono::nanoseconds period() const noexcept { return period_; }
    std::uint64_t            ticks()  const noexcept { return n_; }

private:
    std::chrono::nanoseconds    period_;
    std::chrono::nanoseconds    spin_lead_;
    std::atomic<std::uint32_t>* skip_cnt_;

    Clock::time_point next_;                 // 下一个理论节拍点（绝对时间）
    std::int64_t      min_ = 0;
    std::int64_t      max_ = 0;
    std::int64_t      sum_ = 0;
    std::uint64_t     n_   = 0;
};

}  // namespace rtutil

// 兼容原来的调用写法
using rtutil::set_deadline;
using rtutil::thread_to_rt;
using rtutil::set_affinity;
using rtutil::set_realtime;
using rtutil::policy_name;
using rtutil::setup_rt_thread;
using rtutil::PeriodicLoop;
using rtutil::LatencyStats;
using rtutil::cpu_relax;
using rtutil::PolicyCfs;
using rtutil::PolicyFifo;
using rtutil::PolicyDeadline;

#endif