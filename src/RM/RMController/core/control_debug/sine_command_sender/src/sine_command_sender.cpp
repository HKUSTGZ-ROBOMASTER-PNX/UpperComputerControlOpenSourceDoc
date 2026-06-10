#include "sine_command_sender/sine_command_sender.hpp"

namespace sine_command_sender
{

MessageType parse_message_type(const std::string& type_str)
{
  std::string lower_type = type_str;
  std::transform(lower_type.begin(), lower_type.end(), 
                 lower_type.begin(), ::tolower);
  
  if (lower_type == "float32") {
    return MessageType::FLOAT32;
  } else if (lower_type == "float64") {
    return MessageType::FLOAT64;
  } else {
    throw std::invalid_argument("Unknown message type: " + type_str);
  }
}

SineCommandSender::SineCommandSender()
: Node("sine_command_sender")
{
  // 声明参数
  this->declare_parameter("amplitude", 1.0);
  this->declare_parameter("frequency", 1.0);
  this->declare_parameter("offset", 0.0);
  this->declare_parameter("phase", 0.0);
  this->declare_parameter("publish_frequency", 100.0);
  this->declare_parameter("topic_name", "sine_command");
  this->declare_parameter("message_type", "float64");

  // 获取参数
  amplitude_ = this->get_parameter("amplitude").as_double();
  frequency_ = this->get_parameter("frequency").as_double();
  offset_ = this->get_parameter("offset").as_double();
  phase_ = this->get_parameter("phase").as_double();
  publish_frequency_ = this->get_parameter("publish_frequency").as_double();
  topic_name_ = this->get_parameter("topic_name").as_string();
  std::string message_type_str = this->get_parameter("message_type").as_string();

  // 解析消息类型
  message_type_ = parse_message_type(message_type_str);

  // 创建发布器（根据消息类型）
  if (message_type_ == MessageType::FLOAT32) {
    publisher_ = this->create_publisher<std_msgs::msg::Float32>(topic_name_, 10);
  } else {
    publisher_ = this->create_publisher<std_msgs::msg::Float64>(topic_name_, 10);
  }

  // 记录启动时间
  start_time_ = std::chrono::steady_clock::now();

  // 创建定时器
  auto timer_period = std::chrono::microseconds(
    static_cast<int64_t>(1000000.0 / publish_frequency_));
  timer_ = this->create_wall_timer(
    timer_period,
    std::bind(&SineCommandSender::timer_callback, this));

  // 打印参数信息
  RCLCPP_INFO(this->get_logger(), 
    "SineCommandSender initialized with parameters:");
  RCLCPP_INFO(this->get_logger(), 
    "  - Amplitude: %.6f", amplitude_);
  RCLCPP_INFO(this->get_logger(), 
    "  - Frequency: %.6f Hz", frequency_);
  RCLCPP_INFO(this->get_logger(), 
    "  - Offset: %.6f", offset_);
  RCLCPP_INFO(this->get_logger(), 
    "  - Phase: %.6f rad (%.2f deg)", phase_, phase_ * 180.0 / M_PI);
  RCLCPP_INFO(this->get_logger(), 
    "  - Publish frequency: %.1f Hz", publish_frequency_);
  RCLCPP_INFO(this->get_logger(), 
    "  - Topic: %s", topic_name_.c_str());
  RCLCPP_INFO(this->get_logger(), 
    "  - Message type: %s", message_type_str.c_str());
}

void SineCommandSender::timer_callback()
{
  // 计算当前时间
  auto now = std::chrono::steady_clock::now();
  auto elapsed = std::chrono::duration<double>(now - start_time_).count();
  
  // 计算正弦值
  double sine_value = calculate_sine(elapsed);

  // 发送消息
  if (message_type_ == MessageType::FLOAT32) {
    auto msg = std_msgs::msg::Float32();
    msg.data = static_cast<float>(sine_value);
    std::static_pointer_cast<rclcpp::Publisher<std_msgs::msg::Float32>>(
      publisher_)->publish(msg);
  } else {
    auto msg = std_msgs::msg::Float64();
    msg.data = sine_value;
    std::static_pointer_cast<rclcpp::Publisher<std_msgs::msg::Float64>>(
      publisher_)->publish(msg);
  }
}

double SineCommandSender::calculate_sine(double time_sec)
{
  // 正弦波公式: y = amplitude * sin(2*pi*frequency*t + phase) + offset
  double value = amplitude_ * std::sin(2.0 * M_PI * frequency_ * time_sec + phase_) + offset_;
  return value;
}

}  // namespace sine_command_sender
