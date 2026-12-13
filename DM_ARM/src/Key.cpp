#include "DM_TimerNodes.hpp"
#include "Key.hpp"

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
                std::fprintf(stderr, "[Key_TimerNode] 停用重补\n");
                break;
            case 'v':
                g_arm.Cal_En.store(true);
                std::fprintf(stderr, "[Key_TimerNode] 启用重补\n");
                break;
            default:
                break;
        }
        RCLCPP_INFO(get_logger(), "按键 '%c' 被按下", c);
    }
}