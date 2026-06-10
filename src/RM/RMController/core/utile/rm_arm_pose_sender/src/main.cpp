#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rm_arm_pose_sender/arm_pose_sender_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rm_arm_pose_sender::ArmPoseSenderNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
