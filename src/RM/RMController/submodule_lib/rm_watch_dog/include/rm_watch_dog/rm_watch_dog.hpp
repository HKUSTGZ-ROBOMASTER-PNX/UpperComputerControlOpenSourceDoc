
#ifndef WATCHDOG_HPP_
#define WATCHDOG_HPP_

#include <chrono>
#include <atomic>
#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace RM_hardware_interface{


class Watchdog{

public:

    Watchdog(double timeout)
    : watchdog_timeout_(timeout),
      timeout_ns_(static_cast<int64_t>(timeout * 1e9)),
      last_command_time_ns_(rclcpp::Clock().now().nanoseconds()) {}

    // 是否触发
    bool is_triggered() {
        const int64_t now_ns = rclcpp::Clock().now().nanoseconds();
        const int64_t last_ns = last_command_time_ns_.load(std::memory_order_relaxed);
        const bool timeout = (now_ns - last_ns) > timeout_ns_;
        return timeout && command_used_.load(std::memory_order_relaxed);
    }

    // 重置
    void reset() {
        last_command_time_ns_.store(rclcpp::Clock().now().nanoseconds(), std::memory_order_relaxed);
        command_used_.store(false, std::memory_order_relaxed);
    }

    void set_used() {
        command_used_.store(true, std::memory_order_relaxed);
    }

    bool get_used() {
        return command_used_.load(std::memory_order_relaxed);
    }


private:

    // 看门狗超时时间，单位秒
    double watchdog_timeout_;
    int64_t timeout_ns_;

    // 上次收到命令的时间(ns)
    std::atomic<int64_t> last_command_time_ns_;

    std::atomic<bool> command_used_{true};

};

};

#endif  // WATCHDOG_HPP_
