#include "arm_trajectory_record_replay/trajectory_player_node.hpp"

#include <filesystem>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

#include "yaml-cpp/yaml.h"

namespace arm_trajectory_record_replay
{

TrajectoryPlayerNode::TrajectoryPlayerNode(const rclcpp::NodeOptions & options)
: Node("trajectory_player", options)
{
  load_parameters();
  load_mounts();

  RCLCPP_INFO(
    get_logger(),
    "TrajectoryPlayer initialized with %zu mount(s) from %s",
    mounts_.size(),
    mounts_yaml_path_.c_str());
}

void TrajectoryPlayerNode::load_parameters()
{
  declare_parameter<std::string>("mounts_yaml_path", "");
  get_parameter("mounts_yaml_path", mounts_yaml_path_);

  if (mounts_yaml_path_.empty()) {
    throw std::runtime_error("Parameter 'mounts_yaml_path' must not be empty");
  }
}

void TrajectoryPlayerNode::load_mounts()
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(mounts_yaml_path_);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error(
            "Failed to parse mounts YAML file '" + mounts_yaml_path_ + "': " + e.what());
  }

  const YAML::Node mounts_node = root["mounts"];
  if (!mounts_node || !mounts_node.IsSequence() || mounts_node.size() == 0) {
    throw std::runtime_error("Mounts YAML must contain non-empty sequence 'mounts'");
  }

  std::unordered_set<std::string> seen_names;
  std::unordered_set<std::string> seen_services;

  const std::filesystem::path mounts_file(mounts_yaml_path_);

  for (std::size_t i = 0; i < mounts_node.size(); ++i) {
    const YAML::Node mount_node = mounts_node[i];
    const std::string context = "mounts[" + std::to_string(i) + "]";

    auto mount = std::make_shared<MountedTrajectory>();
    mount->name = read_required_string(mount_node, "name", context);
    mount->service = read_required_string(mount_node, "service", context);
    mount->trajectory_topic = read_required_string(mount_node, "trajectory_topic", context);
    mount->trajectory_file = read_required_string(mount_node, "trajectory_file", context);

    if (!seen_names.insert(mount->name).second) {
      throw std::runtime_error("Duplicated mount name: " + mount->name);
    }
    if (!seen_services.insert(mount->service).second) {
      throw std::runtime_error("Duplicated mount service: " + mount->service);
    }

    const std::filesystem::path resolved_trajectory_path =
      resolve_trajectory_path(mounts_file, mount->trajectory_file);

    mount->trajectory = load_and_validate_trajectory(resolved_trajectory_path);
    mount->trajectory_file = resolved_trajectory_path.string();

    mount->publisher = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      mount->trajectory_topic,
      rclcpp::QoS(10));

    std::weak_ptr<MountedTrajectory> mount_weak = mount;
    mount->trigger_service = create_service<std_srvs::srv::Trigger>(
      mount->service,
      [this, mount_weak](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        auto mount_locked = mount_weak.lock();
        if (!mount_locked) {
          response->success = false;
          response->message = "internal error: mount is no longer available";
          return;
        }
        handle_mount_trigger(mount_locked, request, response);
      });

    RCLCPP_INFO(
      get_logger(),
      "Mounted trajectory '%s': service=%s, topic=%s, points=%zu, file=%s",
      mount->name.c_str(),
      mount->service.c_str(),
      mount->trajectory_topic.c_str(),
      mount->trajectory.points.size(),
      mount->trajectory_file.c_str());

    mounts_.push_back(std::move(mount));
  }
}

std::string TrajectoryPlayerNode::read_required_string(
  const YAML::Node & node,
  const std::string & key,
  const std::string & context) const
{
  const YAML::Node value = node[key];
  if (!value || !value.IsScalar()) {
    throw std::runtime_error(context + " is missing required string field '" + key + "'");
  }

  const std::string parsed = value.as<std::string>();
  if (parsed.empty()) {
    throw std::runtime_error(context + " has empty field '" + key + "'");
  }

  return parsed;
}

std::filesystem::path TrajectoryPlayerNode::resolve_trajectory_path(
  const std::filesystem::path & mounts_file,
  const std::string & raw_trajectory_file) const
{
  std::filesystem::path trajectory_path(raw_trajectory_file);
  if (trajectory_path.is_absolute()) {
    return trajectory_path.lexically_normal();
  }

  const std::filesystem::path base_dir = mounts_file.parent_path().empty() ? "." : mounts_file.parent_path();
  return (base_dir / trajectory_path).lexically_normal();
}

trajectory_msgs::msg::JointTrajectory TrajectoryPlayerNode::load_and_validate_trajectory(
  const std::filesystem::path & path) const
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path.string());
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("Failed to parse trajectory YAML '" + path.string() + "': " + e.what());
  }

  const YAML::Node joint_names_node = root["joint_names"];
  if (!joint_names_node || !joint_names_node.IsSequence() || joint_names_node.size() == 0) {
    throw std::runtime_error("Trajectory file '" + path.string() + "' must have non-empty 'joint_names'");
  }

  std::vector<std::string> joint_names;
  joint_names.reserve(joint_names_node.size());
  for (std::size_t i = 0; i < joint_names_node.size(); ++i) {
    if (!joint_names_node[i].IsScalar()) {
      throw std::runtime_error(
              "Trajectory file '" + path.string() + "': joint_names[" + std::to_string(i) + "] must be string");
    }
    const auto name = joint_names_node[i].as<std::string>();
    if (name.empty()) {
      throw std::runtime_error(
              "Trajectory file '" + path.string() + "': joint_names[" + std::to_string(i) + "] must not be empty");
    }
    joint_names.push_back(name);
  }

  const YAML::Node points_node = root["points"];
  if (!points_node || !points_node.IsSequence() || points_node.size() == 0) {
    throw std::runtime_error("Trajectory file '" + path.string() + "' must have non-empty 'points'");
  }

  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names = joint_names;

  double previous_time = -std::numeric_limits<double>::infinity();

  for (std::size_t i = 0; i < points_node.size(); ++i) {
    const YAML::Node point_node = points_node[i];
    const std::string point_context = "Trajectory file '" + path.string() + "' points[" + std::to_string(i) + "]";

    const YAML::Node time_node = point_node["time_from_start"];
    if (!time_node || !time_node.IsScalar()) {
      throw std::runtime_error(point_context + " missing scalar field 'time_from_start'");
    }
    const double time_from_start = time_node.as<double>();
    if (time_from_start < 0.0) {
      throw std::runtime_error(point_context + " has negative 'time_from_start'");
    }
    if (time_from_start < previous_time) {
      throw std::runtime_error(point_context + " has non-monotonic 'time_from_start'");
    }

    const YAML::Node positions_node = point_node["positions"];
    if (!positions_node || !positions_node.IsSequence()) {
      throw std::runtime_error(point_context + " missing sequence field 'positions'");
    }
    if (positions_node.size() != joint_names.size()) {
      std::ostringstream oss;
      oss << point_context << " has positions size " << positions_node.size()
          << " but expected " << joint_names.size();
      throw std::runtime_error(oss.str());
    }

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(time_from_start);
    point.positions.reserve(positions_node.size());
    for (std::size_t j = 0; j < positions_node.size(); ++j) {
      point.positions.push_back(positions_node[j].as<double>());
    }

    const YAML::Node velocities_node = point_node["velocities"];
    if (velocities_node) {
      if (!velocities_node.IsSequence()) {
        throw std::runtime_error(point_context + " field 'velocities' must be sequence");
      }
      if (velocities_node.size() != joint_names.size()) {
        std::ostringstream oss;
        oss << point_context << " has velocities size " << velocities_node.size()
            << " but expected " << joint_names.size();
        throw std::runtime_error(oss.str());
      }

      point.velocities.reserve(velocities_node.size());
      for (std::size_t j = 0; j < velocities_node.size(); ++j) {
        point.velocities.push_back(velocities_node[j].as<double>());
      }
    }

    trajectory.points.push_back(std::move(point));
    previous_time = time_from_start;
  }

  return trajectory;
}

void TrajectoryPlayerNode::handle_mount_trigger(
  const std::shared_ptr<MountedTrajectory> & mount,
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;

  auto message = mount->trajectory;
  message.header.stamp = now();
  mount->publisher->publish(message);

  std::ostringstream oss;
  oss << "published trajectory '" << mount->name << "' with "
      << message.points.size() << " point(s) to " << mount->trajectory_topic;

  response->success = true;
  response->message = oss.str();

  RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
}

}  // namespace arm_trajectory_record_replay
