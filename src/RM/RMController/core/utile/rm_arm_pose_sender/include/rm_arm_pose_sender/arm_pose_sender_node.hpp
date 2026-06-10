#ifndef RM_ARM_POSE_SENDER__ARM_POSE_SENDER_NODE_HPP_
#define RM_ARM_POSE_SENDER__ARM_POSE_SENDER_NODE_HPP_

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace rm_arm_pose_sender
{

class ArmPoseSenderNode : public rclcpp::Node
{
public:
  explicit ArmPoseSenderNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void loadParameters();
  void createSubscriptions();
  void triggerCallback(
    const std_msgs::msg::Bool::SharedPtr msg,
    const std::string & pose_name);
  void publishTrajectory(const std::string & pose_name);

  // 配置参数
  std::vector<std::string> joint_names_;
  std::map<std::string, std::vector<double>> poses_;
  double duration_;
  std::string topic_prefix_;
  std::string command_topic_;

  // 发布者
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr publisher_;

  // 订阅者容器
  std::vector<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr> subscriptions_;

  // 频率限制状态
  std::map<std::string, rclcpp::Time> last_trigger_time_;
};

}  // namespace rm_arm_pose_sender

#endif  // RM_ARM_POSE_SENDER__ARM_POSE_SENDER_NODE_HPP_
