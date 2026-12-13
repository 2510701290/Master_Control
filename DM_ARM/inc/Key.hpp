#ifndef __KEY_HPP__
#define __KEY_HPP__

#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <termios.h>
// 按键采集：读 stdin，检测到 key 就触发一次
class Key_TimerNode : public rclcpp::Node
{
public:
    explicit Key_TimerNode(char key = 't');
    ~Key_TimerNode() override;

private:
    void key_loop();

    char              key_;
    std::thread       th_;
    std::atomic<bool> running_{true};

    termios old_tio_{};
    bool    tty_ok_{false};
};

#endif