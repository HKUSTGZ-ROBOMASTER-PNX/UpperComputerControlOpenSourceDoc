#ifndef REF_STATE_DIFF_HPP_
#define REF_STATE_DIFF_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <deque>
#include <mutex>
#include <string>

namespace ref_state_diff
{

class RefStateDiff : public rclcpp::Node
{
public:
  RefStateDiff();

private:
  void ref_callback(const std_msgs::msg::Float32::SharedPtr msg);
  void state_callback(const std_msgs::msg::Float32::SharedPtr msg);
  void maybe_publish_error();
  void prune_window(const rclcpp::Time & now);
  void publish_stats(const rclcpp::Time & now);
  bool data_fresh(const rclcpp::Time & now) const;

  // parameters
  std::string ref_topic_;
  std::string state_topic_;
  std::string error_topic_;
  std::string abs_error_topic_;
  std::string mean_topic_;
  std::string variance_topic_;
  std::string abs_mean_topic_;
  std::string abs_variance_topic_;
  double max_staleness_sec_;
  double log_throttle_sec_;
  double window_duration_sec_;
  bool publish_abs_error_;

  // data buffer
  mutable std::mutex mutex_;
  bool has_ref_{false};
  bool has_state_{false};
  float last_ref_{0.0f};
  float last_state_{0.0f};
  rclcpp::Time last_ref_time_;
  rclcpp::Time last_state_time_;
  std::deque<std::pair<rclcpp::Time, float>> window_;  // time, error

  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr ref_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr state_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr error_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr abs_error_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr mean_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr variance_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr abs_mean_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr abs_variance_pub_;
};

}  // namespace ref_state_diff

#endif  // REF_STATE_DIFF_HPP_
