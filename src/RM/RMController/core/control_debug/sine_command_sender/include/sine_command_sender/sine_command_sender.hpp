#ifndef SINE_COMMAND_SENDER_HPP_
#define SINE_COMMAND_SENDER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <chrono>
#include <cmath>
#include <string>
#include <memory>

namespace sine_command_sender
{

/**
 * @brief 消息类型枚举
 */
enum class MessageType
{
  FLOAT32,  // std_msgs::msg::Float32
  FLOAT64   // std_msgs::msg::Float64
};

/**
 * @brief 解析消息类型字符串
 * @param type_str 消息类型字符串 ("float32" 或 "float64")
 * @return 消息类型枚举值
 */
MessageType parse_message_type(const std::string& type_str);

/**
 * @brief 正弦命令发送器节点
 * 
 * 发送配置的正弦波形命令到指定的ROS2主题
 */
class SineCommandSender : public rclcpp::Node
{
public:
  /**
   * @brief 构造函数
   */
  SineCommandSender();

  /**
   * @brief 析构函数
   */
  ~SineCommandSender() = default;

private:
  /**
   * @brief 定时器回调函数
   */
  void timer_callback();

  /**
   * @brief 计算正弦波值
   * @param time_sec 当前时间（秒）
   * @return 正弦波值
   */
  double calculate_sine(double time_sec);

  // 参数
  double amplitude_;           // 振幅
  double frequency_;           // 频率 (Hz)
  double offset_;              // 偏移值
  double phase_;               // 相位 (rad)
  double publish_frequency_;   // 发送频率 (Hz)
  std::string topic_name_;     // 发送的主题名
  MessageType message_type_;   // 消息类型

  // 发布器
  std::shared_ptr<rclcpp::PublisherBase> publisher_;

  // 定时器
  rclcpp::TimerBase::SharedPtr timer_;

  // 开始时间
  std::chrono::steady_clock::time_point start_time_;
};

}  // namespace sine_command_sender

#endif  // SINE_COMMAND_SENDER_HPP_
