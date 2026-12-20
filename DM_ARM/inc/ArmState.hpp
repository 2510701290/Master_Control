#ifndef __ARM_STATE_HPP__
#define __ARM_STATE_HPP__

// 公共定义 + 机械臂状态/力矩共享结构体
//   JOINT_NUM / DmArray / g_tx_skip  —— 各节点共用
//   ArmState (g_arm)                 —— 关节位置/速度快照 + 计算使能开关
//   Arm_Torque (g_arm_torque)        —— 下发到 DM_Send 的每关节力矩
//   Arm_P_D (g_arm_pd)               —— 每关节 kp/kd
//   Arm_Tar_Pos                      —— 单点目标位置（6 关节）
//   Arm_Trajectory (g_arm_tar_pos)   —— 目标轨迹（Arm_Tar_Pos 缓冲，点数可设）

#include "DM_Motor/DM_Motor.hpp"

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

inline constexpr std::size_t JOINT_NUM = 6;

// 六台达妙电机，节点构造时统一用这个别名传进来
using DmArray = std::array<std::shared_ptr<MOTOR_DM>, JOINT_NUM>;

inline std::atomic<uint32_t> g_tx_skip{0};

struct ArmState
{
    // 计算使能
    std::atomic<bool> Cal_En{false};
    std::atomic<bool> G_En{false};
    std::array<std::atomic<bool>, JOINT_NUM> Cal_ID_En;

    // 写入：同时存电机角/速 与 关节角/速
    void set(std::size_t i, float motor_p, float motor_v, float joint_p, float joint_v)
    {
        if (i >= JOINT_NUM)                 // 防御：下标越界直接丢弃
            return;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            motor_pos_[i] = motor_p;
            motor_vel_[i] = motor_v;
            pos_[i]       = joint_p;
            vel_[i]       = joint_v;
            valid_  |= static_cast<uint8_t>(1u << i);
            EN_Motor  |= static_cast<uint8_t>(1u << i);   // 标记"这批里哪台有更新"
        }
        cv_.notify_one();          // 放锁之后再通知，避免被唤醒的线程立刻又阻塞
    }

    // 消费线程：阻塞到 EN_Motor 非 0，返回本次更新的电机掩码 + 关节位置/速度快照
    uint8_t wait(std::array<float, JOINT_NUM>& pos, std::array<float, JOINT_NUM>& vel)
    {
        std::unique_lock<std::mutex> lk(mtx_);
        cv_.wait(lk, [this] { return EN_Motor != 0 || stop_; });
        const uint8_t mask = EN_Motor;
        EN_Motor = 0;                 // 消费掉，下次再等新的
        pos = pos_;                   // 锁内拷 48 字节，纳秒级
        vel = vel_;
        return mask;
    }

    // 非阻塞读全量关节位置/速度快照（固定节拍的动力学补偿用，不等待更新）
    void snapshot_pos(std::array<float, JOINT_NUM>& pos)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        pos = pos_;
    }

    void snapshot_vel(std::array<float, JOINT_NUM>& vel)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        vel = vel_;
    }

    // 非阻塞读全量电机位置/速度快照（轨迹设置、下发用）
    void snapshot_motor_pos(std::array<float, JOINT_NUM>& pos)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        pos = motor_pos_;
    }

    void snapshot_motor_vel(std::array<float, JOINT_NUM>& vel)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        vel = motor_vel_;
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lk(mtx_);
            stop_ = true;
        }
        cv_.notify_all();
    }

private:
    std::array<float, JOINT_NUM> pos_{};        // 关节角
    std::array<float, JOINT_NUM> vel_{};        // 关节角速度
    std::array<float, JOINT_NUM> motor_pos_{};  // 电机角 mang_inf
    std::array<float, JOINT_NUM> motor_vel_{};  // 电机速度 sp
    uint8_t valid_ = 0;
    uint8_t EN_Motor = 0;
    bool    stop_  = false;
    std::mutex mtx_;
    std::condition_variable cv_;
};
inline ArmState g_arm;


struct Arm_Torque
{
    Arm_Torque() noexcept
    {
        for (auto &t : tau_)
            t.store(0.0f, std::memory_order_relaxed);
    }

    // 写
    void set(std::size_t i, float t) noexcept
    {
        tau_[i].store(t, std::memory_order_relaxed);
    }

    // 读
    float get(std::size_t i) const noexcept
    {
        return tau_[i].load(std::memory_order_relaxed);
    }

    void snapshot(std::array<float, JOINT_NUM> &out) const noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            out[i] = tau_[i].load(std::memory_order_relaxed);
    }

    void zero() noexcept
    {
        for (auto &t : tau_)
            t.store(0.0f, std::memory_order_relaxed);
    }

private:
    std::array<std::atomic<float>, JOINT_NUM> tau_{};
};
inline Arm_Torque g_arm_torque;


struct Arm_P_D
{
    Arm_P_D() noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
        {
            kp_[i].store(0.0f, std::memory_order_relaxed);
            kd_[i].store(0.0f, std::memory_order_relaxed);
            en_[i].store(false, std::memory_order_relaxed);
        }
    }

    // PD 使能保护（按关节）
    void set_en(std::size_t i, bool en) noexcept
    {
        if (i >= JOINT_NUM)
            return;
        en_[i].store(en, std::memory_order_release);
    }

    bool get_en(std::size_t i) const noexcept
    {
        if (i >= JOINT_NUM)
            return false;
        return en_[i].load(std::memory_order_acquire);
    }

    void set_all_en(bool en) noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            en_[i].store(en, std::memory_order_release);
    }

    // 写单个关节的 kp / kd
    void set_kp(std::size_t i, float kp) noexcept
    {
        if (i >= JOINT_NUM)
            return;
        kp_[i].store(kp, std::memory_order_relaxed);
    }

    void set_kd(std::size_t i, float kd) noexcept
    {
        if (i >= JOINT_NUM)
            return;
        kd_[i].store(kd, std::memory_order_relaxed);
    }

    void set(std::size_t i, float kp, float kd) noexcept
    {
        if (i >= JOINT_NUM)
            return;
        kp_[i].store(kp, std::memory_order_relaxed);
        kd_[i].store(kd, std::memory_order_relaxed);
    }

    // 读单个关节的 kp / kd
    float get_kp(std::size_t i) const noexcept
    {
        if (i >= JOINT_NUM)
            return 0.0f;
        return kp_[i].load(std::memory_order_relaxed);
    }

    float get_kd(std::size_t i) const noexcept
    {
        if (i >= JOINT_NUM)
            return 0.0f;
        return kd_[i].load(std::memory_order_relaxed);
    }

    // 读所有关节的 kp / kd
    void snapshot_kp(std::array<float, JOINT_NUM> &out_kp) const noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            out_kp[i] = kp_[i].load(std::memory_order_relaxed);
    }

    void snapshot_kd(std::array<float, JOINT_NUM> &out_kd) const noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            out_kd[i] = kd_[i].load(std::memory_order_relaxed);
    }

    // 设置全部 kp
    void set_all_kp(const std::array<float, JOINT_NUM> &kp) noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            kp_[i].store(kp[i], std::memory_order_relaxed);
    }

    // 设置全部 kd
    void set_all_kd(const std::array<float, JOINT_NUM> &kd) noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            kd_[i].store(kd[i], std::memory_order_relaxed);
    }

    bool any_en() const noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            if (en_[i].load(std::memory_order_acquire))
                return true;
        return false;
    }

    void zero() noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
        {
            en_[i].store(false, std::memory_order_release);
            kp_[i].store(0.0f, std::memory_order_relaxed);
            kd_[i].store(0.0f, std::memory_order_relaxed);
        }
    }

private:
    std::array<std::atomic<float>, JOINT_NUM> kp_{};
    std::array<std::atomic<float>, JOINT_NUM> kd_{};
    std::array<std::atomic<bool>, JOINT_NUM>  en_{};   // PD 使能保护
};
inline Arm_P_D g_arm_pd;


struct Arm_Tar_Pos
{
    Arm_Tar_Pos() noexcept
    {
        for (auto &p : pos_)
            p.store(0.0f, std::memory_order_relaxed);
    }

    // 写单个
    void set(std::size_t i, float p) noexcept
    {
        if (i >= JOINT_NUM)
            return;
        pos_[i].store(p, std::memory_order_relaxed);
    }

    // 读单个
    float get(std::size_t i) const noexcept
    {
        if (i >= JOINT_NUM)
            return 0.0f;
        return pos_[i].load(std::memory_order_relaxed);
    }

    // 写所有
    void set_all(const std::array<float, JOINT_NUM> &in) noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            pos_[i].store(in[i], std::memory_order_relaxed);
    }

    // 读所有
    void snapshot(std::array<float, JOINT_NUM> &out) const noexcept
    {
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            out[i] = pos_[i].load(std::memory_order_relaxed);
    }

private:
    std::array<std::atomic<float>, JOINT_NUM> pos_{};
};


// 轨迹缓冲容量：最多存 TRAJ_MAX_LEN 个点，实际点数由 set_all 决定
inline constexpr std::size_t TRAJ_MAX_LEN = 5000;
inline constexpr std::size_t TRAJ_IDX_NO_CUR = TRAJ_MAX_LEN;   // 未选中任何点时的索引
inline constexpr std::size_t Init_TAR_POS_IDX = 0;   // 当前目标点索引（点[0]）是轨迹的起点
inline constexpr int         TRAJ_DT_MS = 1;         // 每个点之间间隔 1ms（1000Hz）
inline constexpr float       TRAJ_DT_SEC = TRAJ_DT_MS / 1000.0f;

// 轨迹设置优先级：数值越大优先级越高，低优先级不能覆盖高优先级
inline constexpr int TRAJ_PRIO_MIN = 0;     // 自动重规划（最低）
inline constexpr int TRAJ_PRIO_KEY = 100;   // Key 手动设置（最高）

using Arm_TrajPoint = std::array<float, JOINT_NUM>;
using Arm_TrajData = std::vector<Arm_TrajPoint>;

// 目标位置轨迹：轨迹点直接存电机角度（mang_inf），DM_Send 可直接下发
struct Arm_Trajectory
{
    using Point = Arm_TrajPoint;

    Arm_Trajectory() noexcept
    {
        for (std::size_t i = 0; i < TRAJ_MAX_LEN; ++i)
        {
            for (auto &x : vel_[i])
                x.store(0.0f, std::memory_order_relaxed);
            vel_ready_[i].store(false, std::memory_order_relaxed);
        }
    }

    // ── 轨迹点读写 ──
    Arm_Tar_Pos &operator[](std::size_t idx) noexcept { return pts_[idx]; }
    const Arm_Tar_Pos &operator[](std::size_t idx) const noexcept { return pts_[idx]; }

    // 整条轨迹写：同时设置轨迹点数 n（n ∈ [1, TRAJ_MAX_LEN]）
    // prio 越高优先级越高；低于当前优先级的设置会被拒绝
    bool set_all(const Point *in, std::size_t n, int prio = TRAJ_PRIO_MIN) noexcept
    {
        if (!in || n == 0 || n > TRAJ_MAX_LEN)
            return false;
        std::lock_guard<std::mutex> lk(mtx_);
        if (prio < prio_.load(std::memory_order_acquire))
            return false;
        for (std::size_t i = 0; i < n; ++i)
            pts_[i].set_all(in[i]);
        for (std::size_t i = 0; i < TRAJ_MAX_LEN; ++i)
            vel_ready_[i].store(false, std::memory_order_release); // 轨迹变了，速度需重算
        len_.store(n, std::memory_order_release);
        idx_.store(Init_TAR_POS_IDX, std::memory_order_release);   // 当前索引回到起点 0
        prio_.store(prio, std::memory_order_release);
        seq_.fetch_add(1, std::memory_order_acq_rel);              // 通知速度计算任务重算
        return true;
    }

    bool set_all(const std::vector<Point> &in, int prio = TRAJ_PRIO_MIN) noexcept
    {
        return set_all(in.data(), in.size(), prio);
    }

    // 设为空轨迹：点数清 0、索引失效、速度清零并标为未计算
    void clear() noexcept
    {
        std::lock_guard<std::mutex> lk(mtx_);
        zero_vel();
        len_.store(0, std::memory_order_release);
        idx_.store(TRAJ_IDX_NO_CUR, std::memory_order_release);
        prio_.store(TRAJ_PRIO_MIN, std::memory_order_release);
        seq_.fetch_add(1, std::memory_order_acq_rel);
    }

    // 轨迹优先级 / 重设序列号
    int priority() const noexcept
    {
        return prio_.load(std::memory_order_acquire);
    }

    uint32_t seq() const noexcept
    {
        return seq_.load(std::memory_order_acquire);
    }

    // ── 点数 / 索引 ──
    std::size_t len() const noexcept
    {
        return len_.load(std::memory_order_acquire);
    }

    std::size_t idx() const noexcept
    {
        return idx_.load(std::memory_order_acquire);
    }

    bool set_idx(std::size_t i) noexcept
    {
        if (i >= len())
            return false;
        idx_.store(i, std::memory_order_release);
        return true;
    }

    bool inc_idx() noexcept
    {
        const std::size_t n = len();
        const std::size_t i = idx_.load(std::memory_order_acquire);
        if (i + 1 >= n)
            return false;
        idx_.store(i + 1, std::memory_order_release);
        return true;
    }

    void reset_idx() noexcept
    {
        idx_.store(Init_TAR_POS_IDX, std::memory_order_release);
    }

    // ── 相邻两点之间的速度 ──
    // 第 i 个间隔的速度是否已计算完（false = 未算/已失效，读该点速度返回 0）
    bool vel_ready(std::size_t i) const noexcept
    {
        if (i >= TRAJ_MAX_LEN)
            return false;
        return vel_ready_[i].load(std::memory_order_acquire);
    }

    // 手动标记所有点速度失效（直接改了轨迹点后调用）
    void invalidate_vel() noexcept
    {
        for (std::size_t i = 0; i < TRAJ_MAX_LEN; ++i)
            vel_ready_[i].store(false, std::memory_order_release);
    }

    // 计算各轨迹点的速度（点频 1000Hz，dt = TRAJ_DT_SEC = 1ms）
    //   内部点：中心差分 v[i] = (p[i+1] - p[i-1]) / (2*dt)
    //   起止点：速度为 0（对应五次 Hermite 曲线端点速度/加速度平滑起停）
    //   每个点算完立刻置该点 vel_ready_[i] = true
    // 复杂度 O(n*6)，n<=500 时约 3000 次原子读写，远小于 1ms 周期。
    bool compute_vel() noexcept
    {
        std::lock_guard<std::mutex> lk(mtx_);
        invalidate_vel();
        const std::size_t n = len();
        if (n == 0)
        {
            zero_vel();
            return false;
        }
        if (n == 1)
        {
            for (auto &x : vel_[0])
                x.store(0.0f, std::memory_order_relaxed);
            vel_ready_[0].store(true, std::memory_order_release);
            return true;
        }

        // 起点速度 0
        for (std::size_t j = 0; j < JOINT_NUM; ++j)
            vel_[0][j].store(0.0f, std::memory_order_relaxed);
        vel_ready_[0].store(true, std::memory_order_release);

        // 内部点：中心差分（分段三次/五次 Hermite 样条的节点导数）
        for (std::size_t i = 1; i + 1 < n; ++i)
        {
            for (std::size_t j = 0; j < JOINT_NUM; ++j)
            {
                const float v = (pts_[i + 1].get(j) - pts_[i - 1].get(j))
                              / (2.0f * TRAJ_DT_SEC);
                vel_[i][j].store(v, std::memory_order_relaxed);
            }
            vel_ready_[i].store(true, std::memory_order_release);
        }

        // 终点速度 0
        for (std::size_t j = 0; j < JOINT_NUM; ++j)
            vel_[n - 1][j].store(0.0f, std::memory_order_relaxed);
        vel_ready_[n - 1].store(true, std::memory_order_release);
        return true;
    }

    // 读第 i 个间隔、第 j 个关节的速度（该点未算完返回 0）
    float get_vel(std::size_t i, std::size_t j) const noexcept
    {
        if (!vel_ready(i) || j >= JOINT_NUM)
            return 0.0f;
        return vel_[i][j].load(std::memory_order_relaxed);
    }

    // 读第 i 个间隔的全部关节速度（该点未算完返回全 0）
    void snapshot_vel(std::size_t i, Point &out) const noexcept
    {
        if (!vel_ready(i))
        {
            out.fill(0.0f);
            return;
        }
        for (std::size_t j = 0; j < JOINT_NUM; ++j)
            out[j] = vel_[i][j].load(std::memory_order_relaxed);
    }

    void zero_vel() noexcept
    {
        for (std::size_t i = 0; i < TRAJ_MAX_LEN; ++i)
        {
            vel_ready_[i].store(false, std::memory_order_release);
            for (auto &x : vel_[i])
                x.store(0.0f, std::memory_order_relaxed);
        }
    }

private:
    std::array<Arm_Tar_Pos, TRAJ_MAX_LEN> pts_{};
    std::array<std::array<std::atomic<float>, JOINT_NUM>, TRAJ_MAX_LEN> vel_{};
    std::array<std::atomic<bool>, TRAJ_MAX_LEN> vel_ready_{};   // 每个点（间隔）单独的速度完成标志
    std::atomic<std::size_t> len_{0};                  // 当前轨迹点数
    std::atomic<std::size_t> idx_{TRAJ_IDX_NO_CUR};    // 当前所在轨迹点索引
    std::atomic<int>         prio_{TRAJ_PRIO_MIN};     // 轨迹优先级
    std::atomic<uint32_t>    seq_{0};                  // 每次重设轨迹自增
    std::mutex               mtx_;                     // 序列化 set_all/clear/compute_vel
};
inline Arm_Trajectory g_arm_tar_pos;

#endif // __ARM_STATE_HPP__
