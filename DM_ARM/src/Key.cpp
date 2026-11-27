#include "DM_TimerNodes.hpp"
#include "Key.hpp"

#include <sys/select.h>
#include <unistd.h>

#include <chrono>
#include <thread>

Key_TimerNode::Key_TimerNode(char key)
    : Node("Key_TimerNode"), key_(key)
{
    th_ = std::thread([this] { key_loop(); });
}

Key_TimerNode::~Key_TimerNode()
{
    running_.store(false);
    if (th_.joinable())
        th_.join();
}

void Key_TimerNode::key_loop()
{
    constexpr auto period = std::chrono::milliseconds(1);
    auto next = std::chrono::steady_clock::now();

    while (running_.load(std::memory_order_acquire) && rclcpp::ok())
    {
        next += period;
        std::this_thread::sleep_until(next);

        // 非阻塞检测：0 超时，没按键就立刻返回
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(STDIN_FILENO, &rfds);
        timeval tv{0, 0};
        if (::select(STDIN_FILENO + 1, &rfds, nullptr, nullptr, &tv) <= 0)
            continue;                       // 没数据 / 被信号打断

        char c = 0;
        if (::read(STDIN_FILENO, &c, 1) != 1)
            break;                          // Ctrl-D / 终端断开

        if (c == '\n' || c == '\r')
            continue;                       // 回车不处理

        switch (c)
        {
            case 'c':
                g_arm.Cal_En.store(false);
                g_arm_torque.zero();
                break;
            case 'v':
                g_arm.Cal_En.store(true);
                break;
            default:
                break;
        }

        RCLCPP_INFO(get_logger(), "按键 '%c' 被按下", c);
    }
}