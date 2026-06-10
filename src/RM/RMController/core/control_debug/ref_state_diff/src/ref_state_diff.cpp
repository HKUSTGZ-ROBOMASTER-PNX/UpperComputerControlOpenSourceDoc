#include "ref_state_diff/ref_state_diff.hpp"
#include <cmath>

namespace ref_state_diff
{

RefStateDiff::RefStateDiff()
: Node("ref_state_diff")
{
  this->declare_parameter<std::string>("ref_topic", "/ref");
  this->declare_parameter<std::string>("state_topic", "/state");
  this->declare_parameter<std::string>("error_topic", "/ref_state_error");
  this->declare_parameter<std::string>("abs_error_topic", "/ref_state_abs_error");
  this->declare_parameter<std::string>("mean_topic", "/ref_state_error_mean");
  this->declare_parameter<std::string>("variance_topic", "/ref_state_error_variance");
  this->declare_parameter<std::string>("abs_mean_topic", "/ref_state_abs_error_mean");
  this->declare_parameter<std::string>("abs_variance_topic", "/ref_state_abs_error_variance");
  this->declare_parameter<bool>("publish_abs_error", true);
  this->declare_parameter<double>("max_staleness_sec", 0.5);
  this->declare_parameter<double>("log_throttle_sec", 1.0);
  this->declare_parameter<double>("window_duration_sec", 1.0);

  ref_topic_ = this->get_parameter("ref_topic").as_string();
  state_topic_ = this->get_parameter("state_topic").as_string();
  error_topic_ = this->get_parameter("error_topic").as_string();
  abs_error_topic_ = this->get_parameter("abs_error_topic").as_string();
  mean_topic_ = this->get_parameter("mean_topic").as_string();
  variance_topic_ = this->get_parameter("variance_topic").as_string();
  abs_mean_topic_ = this->get_parameter("abs_mean_topic").as_string();
  abs_variance_topic_ = this->get_parameter("abs_variance_topic").as_string();
  publish_abs_error_ = this->get_parameter("publish_abs_error").as_bool();
  max_staleness_sec_ = this->get_parameter("max_staleness_sec").as_double();
  log_throttle_sec_ = this->get_parameter("log_throttle_sec").as_double();
  window_duration_sec_ = this->get_parameter("window_duration_sec").as_double();

  RCLCPP_INFO(this->get_logger(), "ref_topic: %s", ref_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "state_topic: %s", state_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "error_topic: %s", error_topic_.c_str());
  if (publish_abs_error_) {
    RCLCPP_INFO(this->get_logger(), "abs_error_topic: %s", abs_error_topic_.c_str());
  }
  RCLCPP_INFO(this->get_logger(), "mean_topic: %s", mean_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "variance_topic: %s", variance_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "abs_mean_topic: %s", abs_mean_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "abs_variance_topic: %s", abs_variance_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "window_duration_sec: %.3f", window_duration_sec_);

  ref_sub_ = this->create_subscription<std_msgs::msg::Float32>(
    ref_topic_, rclcpp::QoS(10),
    std::bind(&RefStateDiff::ref_callback, this, std::placeholders::_1));

  state_sub_ = this->create_subscription<std_msgs::msg::Float32>(
    state_topic_, rclcpp::QoS(10),
    std::bind(&RefStateDiff::state_callback, this, std::placeholders::_1));

  error_pub_ = this->create_publisher<std_msgs::msg::Float32>(error_topic_, 10);
  if (publish_abs_error_) {
    abs_error_pub_ = this->create_publisher<std_msgs::msg::Float32>(abs_error_topic_, 10);
  }
  mean_pub_ = this->create_publisher<std_msgs::msg::Float32>(mean_topic_, 10);
  variance_pub_ = this->create_publisher<std_msgs::msg::Float32>(variance_topic_, 10);
  abs_mean_pub_ = this->create_publisher<std_msgs::msg::Float32>(abs_mean_topic_, 10);
  abs_variance_pub_ = this->create_publisher<std_msgs::msg::Float32>(abs_variance_topic_, 10);
}

void RefStateDiff::ref_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(mutex_);
  last_ref_ = msg->data;
  last_ref_time_ = this->get_clock()->now();
  has_ref_ = true;
  maybe_publish_error();
}

void RefStateDiff::state_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(mutex_);
  last_state_ = msg->data;
  last_state_time_ = this->get_clock()->now();
  has_state_ = true;
  maybe_publish_error();
}

bool RefStateDiff::data_fresh(const rclcpp::Time & now) const
{
  if (max_staleness_sec_ <= 0.0) {
    return true;
  }
  if (has_ref_ && (now - last_ref_time_).seconds() > max_staleness_sec_) {
    return false;
  }
  if (has_state_ && (now - last_state_time_).seconds() > max_staleness_sec_) {
    return false;
  }
  return true;
}

void RefStateDiff::maybe_publish_error()
{
  if (!has_ref_ || !has_state_) {
    return;
  }

  auto now = this->get_clock()->now();
  if (!data_fresh(now)) {
    return;
  }

  float error = last_state_ - last_ref_;

  auto msg = std_msgs::msg::Float32();
  msg.data = error;
  error_pub_->publish(msg);

  // push into window and publish stats
  window_.emplace_back(now, error);
  prune_window(now);
  publish_stats(now);

  if (publish_abs_error_ && abs_error_pub_) {
    auto abs_msg = std_msgs::msg::Float32();
    abs_msg.data = std::fabs(error);
    abs_error_pub_->publish(abs_msg);
  }

  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(),
    static_cast<int64_t>(log_throttle_sec_ * 1000.0),
    "ref=%.4f state=%.4f error=%.4f",
    static_cast<double>(last_ref_),
    static_cast<double>(last_state_),
    static_cast<double>(error));
}

void RefStateDiff::prune_window(const rclcpp::Time & now)
{
  if (window_duration_sec_ <= 0.0) {
    window_.clear();
    return;
  }
  const double cutoff = window_duration_sec_;
  while (!window_.empty()) {
    if ((now - window_.front().first).seconds() <= cutoff) {
      break;
    }
    window_.pop_front();
  }
}

void RefStateDiff::publish_stats(const rclcpp::Time & /*now*/)
{
  if (window_.empty()) {
    return;
  }

  double sum = 0.0;
  double abs_sum = 0.0;
  for (const auto & pair : window_) {
    sum += pair.second;
    abs_sum += std::fabs(pair.second);
  }
  double mean = sum / static_cast<double>(window_.size());
  double abs_mean = abs_sum / static_cast<double>(window_.size());

  double var_sum = 0.0;
  double abs_var_sum = 0.0;
  for (const auto & pair : window_) {
    double diff = pair.second - mean;
    var_sum += diff * diff;

    double abs_val = std::fabs(pair.second);
    double abs_diff = abs_val - abs_mean;
    abs_var_sum += abs_diff * abs_diff;
  }
  double variance = var_sum / static_cast<double>(window_.size());
  double abs_variance = abs_var_sum / static_cast<double>(window_.size());

  auto mean_msg = std_msgs::msg::Float32();
  mean_msg.data = static_cast<float>(mean);
  mean_pub_->publish(mean_msg);

  auto var_msg = std_msgs::msg::Float32();
  var_msg.data = static_cast<float>(variance);
  variance_pub_->publish(var_msg);

  auto abs_mean_msg = std_msgs::msg::Float32();
  abs_mean_msg.data = static_cast<float>(abs_mean);
  abs_mean_pub_->publish(abs_mean_msg);

  auto abs_var_msg = std_msgs::msg::Float32();
  abs_var_msg.data = static_cast<float>(abs_variance);
  abs_variance_pub_->publish(abs_var_msg);
}

}  // namespace ref_state_diff

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ref_state_diff::RefStateDiff>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
