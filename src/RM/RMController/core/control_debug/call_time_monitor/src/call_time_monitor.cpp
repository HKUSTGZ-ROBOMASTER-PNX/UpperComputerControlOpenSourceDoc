#include "call_time_monitor/call_time_monitor.hpp"
#include <numeric>

using namespace std::chrono_literals;

namespace call_time_monitor
{

CallTimeMonitor::CallTimeMonitor()
: Node("call_time_monitor")
{
  this->declare_parameter("window_duration_sec", 5.0);
  this->declare_parameter("report_period_sec", 1.0);
  this->declare_parameter("topic_name", "/call_time");
  this->declare_parameter("topic_prefix", "/call_time_stats");
  this->declare_parameter("expected_rate", 0.0);

  window_duration_sec_ = this->get_parameter("window_duration_sec").as_double();
  report_period_sec_ = this->get_parameter("report_period_sec").as_double();
  topic_name_ = this->get_parameter("topic_name").as_string();
  topic_prefix_ = this->get_parameter("topic_prefix").as_string();
  expected_rate_ = this->get_parameter("expected_rate").as_double();

  RCLCPP_INFO(this->get_logger(), "CallTimeMonitor listening on topic: %s", topic_name_.c_str());
  RCLCPP_INFO(this->get_logger(), "Window duration: %.3f s, report every %.3f s", window_duration_sec_, report_period_sec_);

  sub_ = this->create_subscription<std_msgs::msg::Float32>(
    topic_name_, 10,
    std::bind(&CallTimeMonitor::topic_callback, this, std::placeholders::_1));

  auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::duration<double>(report_period_sec_));
  report_timer_ = this->create_wall_timer(
    period, std::bind(&CallTimeMonitor::report_timer_callback, this));

  // create publishers for stats using prefix
  mean_pub_ = this->create_publisher<std_msgs::msg::Float32>(topic_prefix_ + "/mean", 10);
  variance_pub_ = this->create_publisher<std_msgs::msg::Float32>(topic_prefix_ + "/variance", 10);
  stddev_pub_ = this->create_publisher<std_msgs::msg::Float32>(topic_prefix_ + "/stddev", 10);
  min_pub_ = this->create_publisher<std_msgs::msg::Float32>(topic_prefix_ + "/min", 10);
  max_pub_ = this->create_publisher<std_msgs::msg::Float32>(topic_prefix_ + "/max", 10);
  p50_pub_ = this->create_publisher<std_msgs::msg::Float32>(topic_prefix_ + "/p50", 10);
  p90_pub_ = this->create_publisher<std_msgs::msg::Float32>(topic_prefix_ + "/p90", 10);
  p99_pub_ = this->create_publisher<std_msgs::msg::Float32>(topic_prefix_ + "/p99", 10);
  samples_pub_ = this->create_publisher<std_msgs::msg::Int32>(topic_prefix_ + "/samples", 10);
}

void CallTimeMonitor::topic_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(mutex_);
  double val = static_cast<double>(msg->data);
  if (window_.empty()) {
    first_sample_time_ = this->now();
  }
  window_.push_back(val);

  // remove old samples based on approximate time window (using expected_rate_ if provided)
  if (expected_rate_ > 1e-6) {
    // compute max samples to keep
    size_t max_samples = static_cast<size_t>(std::ceil(window_duration_sec_ * expected_rate_));
    while (window_.size() > max_samples) window_.pop_front();
  } else {
    // if expected rate unknown, keep a reasonably large buffer limited by time via report trimming later
    if (window_.size() > 100000) window_.pop_front();
  }
}

void CallTimeMonitor::report_timer_callback()
{
  std::deque<double> copy;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    copy = window_;
  }

  if (copy.empty()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "No samples in window");
    return;
  }

  // compute stats
  double sum = std::accumulate(copy.begin(), copy.end(), 0.0);
  double mean = sum / static_cast<double>(copy.size());

  double sq_sum = 0.0;
  for (double v : copy) sq_sum += (v - mean) * (v - mean);
  double variance = sq_sum / static_cast<double>(copy.size());
  double stddev = std::sqrt(variance);

  double minv = *std::min_element(copy.begin(), copy.end());
  double maxv = *std::max_element(copy.begin(), copy.end());

  // percentiles (approx)
  std::vector<double> sorted(copy.begin(), copy.end());
  std::sort(sorted.begin(), sorted.end());
  auto percentile = [&](double p){
    if (sorted.empty()) return 0.0;
    double idx = p * (sorted.size() - 1);
    size_t lo = static_cast<size_t>(std::floor(idx));
    size_t hi = static_cast<size_t>(std::ceil(idx));
    if (hi == lo) return sorted[lo];
    double frac = idx - lo;
    return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
  };

  double p50 = percentile(0.5);
  double p90 = percentile(0.9);
  double p99 = percentile(0.99);

  // output realtime
  std::ostringstream oss;
  oss.setf(std::ios::fixed); oss<<std::setprecision(6);
  oss << "Samples=" << sorted.size() << ", mean=" << mean << ", stddev=" << stddev
      << ", min=" << minv << ", max=" << maxv
      << ", p50=" << p50 << ", p90=" << p90 << ", p99=" << p99;

  RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());

  // publish stats
  try{
    auto mmsg = std_msgs::msg::Float32(); mmsg.data = static_cast<float>(mean); mean_pub_->publish(mmsg);
    auto vmsg = std_msgs::msg::Float32(); vmsg.data = static_cast<float>(variance); variance_pub_->publish(vmsg);
    auto smsg = std_msgs::msg::Float32(); smsg.data = static_cast<float>(stddev); stddev_pub_->publish(smsg);
    auto minmsg = std_msgs::msg::Float32(); minmsg.data = static_cast<float>(minv); min_pub_->publish(minmsg);
    auto maxmsg = std_msgs::msg::Float32(); maxmsg.data = static_cast<float>(maxv); max_pub_->publish(maxmsg);
    auto p50msg = std_msgs::msg::Float32(); p50msg.data = static_cast<float>(p50); p50_pub_->publish(p50msg);
    auto p90msg = std_msgs::msg::Float32(); p90msg.data = static_cast<float>(p90); p90_pub_->publish(p90msg);
    auto p99msg = std_msgs::msg::Float32(); p99msg.data = static_cast<float>(p99); p99_pub_->publish(p99msg);
    auto samplesmsg = std_msgs::msg::Int32(); samplesmsg.data = static_cast<int32_t>(sorted.size()); samples_pub_->publish(samplesmsg);
  }
  catch(const std::exception & e){
    RCLCPP_ERROR(this->get_logger(), "CallTimeMonitor: failed to publish stats: %s", e.what());
  }
}

} // namespace call_time_monitor

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<call_time_monitor::CallTimeMonitor>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}