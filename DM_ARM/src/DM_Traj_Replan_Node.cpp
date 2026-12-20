#include "DM_Traj_Replan_Node.hpp"
#include "ArmState.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <vector>

// 触发阈值：任一关节 |当前角 - 终端角| 超过此值 [rad]
static constexpr float kMaxJointErr = 0.15f;
// 自动重规划的平均速度 [rad/s]（按最大关节误差计算时长）
static constexpr float kReplanAvgSpeed = 0.5f;
// 检查周期
static constexpr auto kCheckPeriod = std::chrono::milliseconds(10);
// 最小重规划冷却时间，避免反复重规划
static constexpr auto kReplanCooldownMin = std::chrono::milliseconds(1000);

DM_Traj_Replan_Node::DM_Traj_Replan_Node()
    : Node("DM_Traj_Replan_Node")
{
    th_ = std::thread([this] { loop(); });
}

DM_Traj_Replan_Node::~DM_Traj_Replan_Node()
{
    running_.store(false);
    if (th_.joinable())
        th_.join();
}

void DM_Traj_Replan_Node::loop()
{
    auto last_replan = std::chrono::steady_clock::now() - kReplanCooldownMin;
    auto last_cooldown = kReplanCooldownMin;

    std::array<float, JOINT_NUM> cur_pos{};
    std::array<float, JOINT_NUM> goal{};
    std::vector<Arm_TrajPoint> pts(TRAJ_MAX_LEN);

    while (running_.load(std::memory_order_acquire) && rclcpp::ok())
    {
        std::this_thread::sleep_for(kCheckPeriod);
        if (!running_.load(std::memory_order_acquire))
            break;

        const std::size_t n = g_arm_tar_pos.len();
        if (n == 0)
            continue;

        // 高优先级轨迹（如 Key 设置）不允许被自动重规划覆盖
        if (g_arm_tar_pos.priority() > TRAJ_PRIO_MIN)
            continue;

        // 失能/未使能 PD 时不重规划
        if (!g_arm_pd.any_en())
            continue;

        // 终端角度 = 轨迹最后一点（轨迹存的是电机角）
        g_arm_tar_pos[n - 1].snapshot(goal);
        // 当前角度直接取 g_arm 里的电机角
        g_arm.snapshot_motor_pos(cur_pos);

        float max_err = 0.0f;
        for (std::size_t j = 0; j < JOINT_NUM; ++j)
        {
            const float e = std::fabs(cur_pos[j] - goal[j]);
            if (e > max_err)
                max_err = e;
        }
        if (max_err <= kMaxJointErr)
            continue;

        const auto now = std::chrono::steady_clock::now();
        if (now - last_replan < last_cooldown)
            continue;

        // 按平均速度 0.5 rad/s 计算运动时长，再换算成 1000Hz 点数
        const float duration = max_err / kReplanAvgSpeed;
        std::size_t total = static_cast<std::size_t>(duration / TRAJ_DT_SEC + 0.5f) + 1;
        total = std::max<std::size_t>(2, std::min(total, TRAJ_MAX_LEN));
        const float actual_duration = (total - 1) * TRAJ_DT_SEC;

        // 用五次平滑曲线从当前位置平滑过渡到终端角度
        // S(u) = 10u^3 - 15u^4 + 6u^5，起止速度为 0
        for (std::size_t i = 0; i < total; ++i)
        {
            const float u = static_cast<float>(i) / static_cast<float>(total - 1);
            const float u2 = u * u;
            const float u3 = u2 * u;
            const float s  = 10.0f * u3 - 15.0f * u3 * u + 6.0f * u3 * u2;
            for (std::size_t j = 0; j < JOINT_NUM; ++j)
                pts[i][j] = cur_pos[j] + s * (goal[j] - cur_pos[j]);
        }

        if (g_arm_tar_pos.set_all(pts.data(), total, TRAJ_PRIO_MIN))
        {
            last_replan = now;
            // 冷却时间至少覆盖本次运动时长（再留少量余量）
            const auto dur_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::duration<float>(actual_duration + 0.1f));
            last_cooldown = std::max(kReplanCooldownMin, dur_ms);
            const float avg_v = (total > 1)
                                    ? max_err / actual_duration
                                    : 0.0f;
            std::fprintf(stderr,
                         "[traj_replan] max_err=%.3f rad → %zu 点 (%.2fs, avg=%.3f rad/s)\n",
                         max_err, total, actual_duration, avg_v);
        }
        else
        {
            // 被高优先级轨迹拒绝，退避一段时间
            last_replan = now;
            last_cooldown = kReplanCooldownMin;
        }
    }
}
