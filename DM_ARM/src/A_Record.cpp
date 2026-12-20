#include "A_Record.hpp"

#include <pthread.h>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <thread>
#include <utility>

static std::string make_log_path()
{
    std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    char buf[96];
    std::strftime(buf, sizeof(buf),
                  "/home/rm/Desktop/Master_Control/log/dm_arm_%Y%m%d_%H%M%S.csv", &tm);
    return buf;
}

Record_Node::Record_Node(const DmArray &dms, std::string path)
    : Node("Record_Node"),
      dms_(dms),
      path_(path.empty() ? make_log_path() : std::move(path))
{
    std::error_code ec;
    std::filesystem::create_directories("/home/rm/Desktop/Master_Control/log", ec);

    ofs_.open(path_, std::ios::out | std::ios::trunc);
    if (!ofs_.is_open())
    {
        RCLCPP_ERROR(get_logger(), "打不开日志文件 %s，本次不录制", path_.c_str());
        return;                       // running_ 保持 true，但不会起线程
    }

    ofs_ << "t";
    for (int i = 1; i <= int(JOINT_NUM); ++i) ofs_ << ",pos"  << i;   // mang_inf
    for (int i = 1; i <= int(JOINT_NUM); ++i) ofs_ << ",vel"  << i;   // sp
    for (int i = 1; i <= int(JOINT_NUM); ++i) ofs_ << ",tq"   << i;   // 反馈力矩
    for (int i = 1; i <= int(JOINT_NUM); ++i) ofs_ << ",cmd"  << i;   // 指令力矩
    for (int i = 1; i <= int(JOINT_NUM); ++i) ofs_ << ",err"  << i;   // ERR
    for (int i = 1; i <= int(JOINT_NUM); ++i) ofs_ << ",trot" << i;   // 线圈温度
    for (int i = 1; i <= int(JOINT_NUM); ++i) ofs_ << ",tmos" << i;   // MOS 温度
    ofs_ << ",skip";                                                  // 累计放弃追赶次数
    ofs_ << '\n';

    RCLCPP_INFO(get_logger(), "记录到 %s", path_.c_str());
    th_ = std::thread([this] { loop(); });
}

Record_Node::~Record_Node()
{
    running_.store(false);
    if (th_.joinable())
        th_.join();
    ofs_.flush();
}

void Record_Node::loop()
{
    pthread_setname_np(pthread_self(), "dm_record");

    const auto t0   = std::chrono::steady_clock::now();
    auto       next = t0;

    char line[2048];

    unsigned flush_cnt = 0;                 // 累计帧数，用于定期落盘

    while (running_.load(std::memory_order_acquire))
    {
        next += std::chrono::milliseconds(5);            // 200 Hz
        std::this_thread::sleep_until(next);

        const double t = std::chrono::duration<double>(
                             std::chrono::steady_clock::now() - t0).count();

        int n = std::snprintf(line, sizeof(line), "%.4f", t);
        auto append = [&](float v) {
            if (n > 0 && n < int(sizeof(line)) - 32)      // 防止 n 越界后 size 下溢
                n += std::snprintf(line + n, sizeof(line) - n, ",%.5f", v);
        };

        for (const auto &dm : dms_) append(dm ? dm->mang_inf : 0.0f);    // 位置（跨圈）
        for (const auto &dm : dms_) append(dm ? dm->sp       : 0.0f);    // 速度
        for (const auto &dm : dms_) append(dm ? dm->Torque   : 0.0f);    // 反馈力矩
        for (std::size_t i = 0; i < JOINT_NUM; ++i)
            append(g_arm_torque.get(i));                                 // 指令力矩
        for (const auto &dm : dms_)
            if (n > 0 && n < int(sizeof(line)) - 16)      // 同上，防 size 下溢
                n += std::snprintf(line + n, sizeof(line) - n, ",%d",
                                   dm ? int(dm->ERR) : -1);
        for (const auto &dm : dms_) append(dm ? dm->T_Rotor : 0.0f);
        for (const auto &dm : dms_) append(dm ? dm->T_MOS   : 0.0f);

        if (n > 0 && n < int(sizeof(line)) - 16)
            n += std::snprintf(line + n, sizeof(line) - n, ",%u",
                               g_tx_skip.load(std::memory_order_relaxed));

        // ★ 每帧必须以 '\n' 结尾：否则所有帧首尾相连粘成一整行，
        //   按行解析的工具（pandas / genfromtxt / user_py/record.py）全部失效。
        if (n > 0 && n < int(sizeof(line)) - 1)
            line[n++] = '\n';

        if (n > 0)
            ofs_.write(line, n);

        // 每 200 帧（≈1 s）落盘一次：进程被 kill / abort 时最多丢 1 s 数据
        if (++flush_cnt >= 200)
        {
            flush_cnt = 0;
            ofs_.flush();
        }
    }
    ofs_.flush();
}