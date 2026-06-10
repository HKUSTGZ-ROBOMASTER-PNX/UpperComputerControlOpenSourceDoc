#include "rm_arm_pose_sender/arm_pose_sender_node.hpp"

#include <chrono>
#include <functional>

namespace rm_arm_pose_sender
{

ArmPoseSenderNode::ArmPoseSenderNode(const rclcpp::NodeOptions & options)
: Node("arm_pose_sender", options)
{
  RCLCPP_INFO(this->get_logger(), "Initializing ArmPoseSenderNode...");

  // 加载参数
  loadParameters();

  // 创建发布者
  publisher_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
    command_topic_, 10);

  // 创建订阅者
  createSubscriptions();

  RCLCPP_INFO(
    this->get_logger(),
    "ArmPoseSenderNode initialized with %zu poses", poses_.size());
}

void ArmPoseSenderNode::loadParameters()
{
  // 声明并获取参数
  this->declare_parameter<std::vector<std::string>>("joint_names", std::vector<std::string>{});
  this->declare_parameter<double>("duration", 1.0);
  this->declare_parameter<std::string>("topic_prefix", "~");
  this->declare_parameter<std::string>(
    "command_topic",
    "/arm_controller/joint_trajectory");

  this->get_parameter("joint_names", joint_names_);
  this->get_parameter("duration", duration_);
  this->get_parameter("topic_prefix", topic_prefix_);
  this->get_parameter("command_topic", command_topic_);

  // 验证 joint_names
  if (joint_names_.empty()) {
    RCLCPP_ERROR(this->get_logger(), "Parameter 'joint_names' cannot be empty!");
    throw std::runtime_error("Invalid configuration: joint_names is empty");
  }

  // 验证 duration
  if (duration_ <= 0.0) {
    RCLCPP_ERROR(this->get_logger(), "Parameter 'duration' must be positive!");
    throw std::runtime_error("Invalid configuration: duration <= 0");
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Configuration: %zu joints, duration=%.2f s",
    joint_names_.size(), duration_);

  const std::string poses_param = "poses.";

  this->declare_parameter<std::vector<std::string>>(
    poses_param + "names", std::vector<std::string>{}
  );
  auto param_names = this->get_parameter(poses_param + "names").as_string_array();

  RCLCPP_INFO(
    this->get_logger(),
    "Loading %zu poses", param_names.size());
  
  for (const auto & param_name : param_names) {
    // 提取 pose_name (格式: poses.pose_name)
    std::vector<double> joint_values;
    this->declare_parameter<std::vector<double>>(poses_param + param_name, std::vector<double>{});
    this->get_parameter(poses_param + param_name, joint_values);

    // 验证关节数量
    if (joint_values.size() != joint_names_.size()) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Pose '%s' has %zu values, but %zu joints expected. Skipping.",
        param_name.c_str(), joint_values.size(), joint_names_.size());
      continue;
    }

    poses_[param_name] = joint_values;
    RCLCPP_INFO(this->get_logger(), "Loaded pose: %s", param_name.c_str());
  }

  if (poses_.empty()) {
    RCLCPP_WARN(this->get_logger(), "No poses configured!");
  }
}

void ArmPoseSenderNode::createSubscriptions()
{
  for (const auto & [pose_name, joint_values] : poses_) {
    std::string topic_name = topic_prefix_.size() > 0 ? topic_prefix_ + "/" + pose_name + "/trigger" : pose_name + "/trigger";

    auto subscription = this->create_subscription<std_msgs::msg::Bool>(
      topic_name,
      10,
      [this, pose_name](const std_msgs::msg::Bool::SharedPtr msg) {
        this->triggerCallback(msg, pose_name);
      });

    subscriptions_.push_back(subscription);

    RCLCPP_INFO(
      this->get_logger(),
      "Subscribed to: %s", topic_name.c_str());
  }
}

void ArmPoseSenderNode::triggerCallback(
  const std_msgs::msg::Bool::SharedPtr msg,
  const std::string & pose_name)
{
  // 只响应 true
  if (!msg->data) {
    return;
  }

  RCLCPP_DEBUG(this->get_logger(), "Trigger received for pose: %s", pose_name.c_str());

  // 发布轨迹
  publishTrajectory(pose_name);
}

void ArmPoseSenderNode::publishTrajectory(const std::string & pose_name)
{
  // 查找 pose
  auto it = poses_.find(pose_name);
  if (it == poses_.end()) {
    RCLCPP_WARN(this->get_logger(), "Unknown pose: %s", pose_name.c_str());
    return;
  }

  // 构造 JointTrajectory 消息
  auto msg = trajectory_msgs::msg::JointTrajectory();
  msg.header.stamp = this->now();
  msg.joint_names = joint_names_;

  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = it->second;
  point.time_from_start = rclcpp::Duration::from_seconds(duration_);

  msg.points.push_back(point);

  // 发布
  publisher_->publish(msg);

  RCLCPP_INFO(this->get_logger(), "Published trajectory for pose: %s", pose_name.c_str());
}

}  // namespace rm_arm_pose_sender

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_arm_pose_sender::ArmPoseSenderNode)
