#ifndef CALL_TIME_MONITOR_HPP_
#define CALL_TIME_MONITOR_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <deque>
#include <mutex>
#include <std_msgs/msg/int32.hpp>

namespace call_time_monitor
{

class CallTimeMonitor : public rclcpp::Node
{
public:
  CallTimeMonitor();
  ~CallTimeMonitor() = default;

private:
  void topic_callback(const std_msgs::msg::Float32::SharedPtr msg);
  void report_timer_callback();

  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  // publishers for stats
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr mean_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr variance_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr stddev_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr min_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr max_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr p50_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr p90_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr p99_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr samples_pub_;

  std::deque<double> window_; // sliding window of values (seconds or ms depending on publisher)
  std::mutex mutex_;

  // params
  double window_duration_sec_; // how long window spans in seconds
  double report_period_sec_; // how often to report
  double expected_rate_; // expected publish rate (Hz), optional
  std::string topic_name_;
  std::string topic_prefix_;

  // internal
  rclcpp::Time first_sample_time_;
};

} // namespace call_time_monitor

#endif // CALL_TIME_MONITOR_HPP_