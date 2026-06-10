#ifndef ARM_TRAJECTORY_RECORD_REPLAY__TRAJECTORY_PLAYER_NODE_HPP_
#define ARM_TRAJECTORY_RECORD_REPLAY__TRAJECTORY_PLAYER_NODE_HPP_

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "yaml-cpp/yaml.h"

namespace arm_trajectory_record_replay
{

struct MountedTrajectory
{
  std::string name;
  std::string service;
  std::string trajectory_topic;
  std::string trajectory_file;

  trajectory_msgs::msg::JointTrajectory trajectory;

  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr publisher;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trigger_service;
};

class TrajectoryPlayerNode : public rclcpp::Node
{
public:
  explicit TrajectoryPlayerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void load_parameters();
  void load_mounts();

  std::string read_required_string(
    const YAML::Node & node,
    const std::string & key,
    const std::string & context) const;

  trajectory_msgs::msg::JointTrajectory load_and_validate_trajectory(
    const std::filesystem::path & path) const;

  void handle_mount_trigger(
    const std::shared_ptr<MountedTrajectory> & mount,
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  std::filesystem::path resolve_trajectory_path(
    const std::filesystem::path & mounts_file,
    const std::string & raw_trajectory_file) const;

  std::string mounts_yaml_path_;
  std::vector<std::shared_ptr<MountedTrajectory>> mounts_;
};

}  // namespace arm_trajectory_record_replay

#endif  // ARM_TRAJECTORY_RECORD_REPLAY__TRAJECTORY_PLAYER_NODE_HPP_
