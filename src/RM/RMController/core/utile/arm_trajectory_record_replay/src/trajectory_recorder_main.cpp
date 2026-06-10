#include "arm_trajectory_record_replay/trajectory_recorder_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<arm_trajectory_record_replay::TrajectoryRecorderNode>();

  try {
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "Unhandled exception: %s", e.what());
  }

  rclcpp::shutdown();
  return 0;
}
