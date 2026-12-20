#include "Key.hpp"
#include "ArmState.hpp"

#include <sys/select.h>
#include <unistd.h>

#include <chrono>
#include <thread>


Key_TimerNode::Key_TimerNode(char key)
    : Node("Key_TimerNode"), key_(key)
{
    tty_ok_ = (::isatty(STDIN_FILENO) == 1);
    if (tty_ok_)
    {
        ::tcgetattr(STDIN_FILENO, &old_tio_);
        termios tio = old_tio_;
        tio.c_lflag &= ~(ICANON | ECHO);   // 关行缓冲 + 关回显
        tio.c_cc[VMIN]  = 0;
        tio.c_cc[VTIME] = 0;
        ::tcsetattr(STDIN_FILENO, TCSANOW, &tio);
    }
    else
    {
        std::fprintf(stderr, "[Key_TimerNode] stdin 不是终端，按键不可用\n");
    }
    th_ = std::thread([this] { key_loop(); });
}

Key_TimerNode::~Key_TimerNode()
{
    running_.store(false);
    if (tty_ok_)
        ::tcsetattr(STDIN_FILENO, TCSANOW, &old_tio_);
}

void Key_TimerNode::key_loop()
{
    while (running_.load(std::memory_order_acquire) && rclcpp::ok())
    {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(STDIN_FILENO, &rfds);
        timeval tv{0, 200'000};            // 200ms；无按键时睡眠，不占 CPU

        const int r = ::select(STDIN_FILENO + 1, &rfds, nullptr, nullptr, &tv);
        if (r == 0)  continue;              // 超时
        if (r < 0)
        {
            if (errno == EINTR) continue;   // 被信号打断
            std::fprintf(stderr, "[Key_TimerNode] select: %s\n", std::strerror(errno));
            break;
        }

        char c = 0;
        const ssize_t n = ::read(STDIN_FILENO, &c, 1);
        if (n == 0)                          // 只有非 tty 的管道才会到这里
        {
            std::fprintf(stderr, "[Key_TimerNode] stdin EOF，按键线程退出\n");
            break;
        }
        if (n < 0)
        {
            if (errno == EINTR || errno == EAGAIN) continue;
            std::fprintf(stderr, "[Key_TimerNode] read: %s\n", std::strerror(errno));
            break;
        }

        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (c == '\n' || c == '\r') continue;

        switch (c)
        {
            case 'c':
                g_arm.Cal_En.store(false);
                g_arm_torque.zero();
                g_arm_pd.zero();
                g_arm_tar_pos.reset_idx();
                g_arm_tar_pos.zero_vel();
                g_arm_tar_pos.clear();
                std::fprintf(stderr, "[Key_TimerNode] 失能\n");
                break;
            case 'v':
                g_arm.Cal_En.store(true);
                std::fprintf(stderr, "[Key_TimerNode] 启用重补\n");
                break;
            case 'k':
            {
                // 目标位置设为当前位置（轨迹只含 1 个点，索引归 0）
                // 轨迹存电机角，直接取 g_arm 里的电机角
                std::array<float, JOINT_NUM> cur_motor{};
                g_arm.snapshot_motor_pos(cur_motor);
                g_arm_tar_pos.set_all(&cur_motor, 1, TRAJ_PRIO_KEY);

                // 各关节 kp/kd 起步值（J1..J6）
                const std::array<float, JOINT_NUM> kp = {25.f, 120.f, 100.f, 20.f, 30.f, 3.f};
                const std::array<float, JOINT_NUM> kd = {6.f,  12.f,  6.f,  2.0f, 2.0f, 0.35f};
                g_arm_pd.set_all_kp(kp);
                g_arm_pd.set_all_kd(kd);
                // PD 使能保护：逐个关节使能
                // for (std::size_t j = 0; j < JOINT_NUM; ++j)
                    g_arm_pd.set_en(0, true);
                    g_arm_pd.set_en(1, true);
                    g_arm_pd.set_en(2, true);
                    g_arm_pd.set_en(3, true);
                    g_arm_pd.set_en(4, true);

                std::fprintf(stderr, "[Key_TimerNode] 目标=当前位置，PD 已使能\n");
                break;
            }
            
            case 'a':
                g_arm_pd.set_kp(0, g_arm_pd.get_kp(1) + 5.0f);
                std::fprintf(stderr, "[Key_TimerNode] J2 kp=%f\n", g_arm_pd.get_kp(1));
                break;
            case 'd':
                g_arm_pd.set_kp(0, g_arm_pd.get_kp(1) - 5.0f);
                std::fprintf(stderr, "[Key_TimerNode] J2 kp=%f\n", g_arm_pd.get_kp(1));
                break;
            default:
                break;
        }
        RCLCPP_INFO(get_logger(), "按键 '%c' 被按下", c);
    }
}