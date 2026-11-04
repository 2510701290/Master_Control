#ifndef __RTUTIL__
#define __RTUTIL__


#pragma once
#include <pthread.h>
#include <sched.h>
#include <cerrno>
#include <cstdio>
#include <cstring>

// 把"当前线程"设成 SCHED_FIFO + 绑核。失败一般是没权限（非 root / 无 CAP_SYS_NICE）
inline bool thread_to_rt(int prio, int cpu = -1)
{
    sched_param sp{};
    sp.sched_priority = prio;                    // 1..99，越大越优先
    const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0)
    {
        std::fprintf(stderr, "[rt] SCHED_FIFO %d 失败: %s\n", prio, std::strerror(rc));
        return false;
    }

    if (cpu >= 0)
    {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(cpu, &set);
        if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0)
            std::fprintf(stderr, "[rt] 绑核 CPU%d 失败\n", cpu);
    }
    return true;
}

#endif