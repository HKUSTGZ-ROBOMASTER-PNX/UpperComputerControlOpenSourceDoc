#ifndef ARM_TRAJECTORY_RECORD_REPLAY__TRAJECTORY_RECORDER_NODE_HPP_
#define ARM_TRAJECTORY_RECORD_REPLAY__TRAJECTORY_RECORDER_NODE_HPP_

#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace arm_trajectory_record_replay
{

struct RecordedSample
{
  double time_from_start_sec{0.0};
  std::vector<double> positions;
  std::optional<std::vector<double>> velocities;
};

class TrajectoryRecorderNode : public rclcpp::Node
{
public:
  explicit TrajectoryRecorderNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void load_parameters();
  void validate_parameters() const;

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  void handle_start_recording(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  void handle_stop_and_save(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  bool extract_joint_ordered_sample(
    const sensor_msgs::msg::JointState & msg,
    RecordedSample & sample,
    std::string & error_reason) const;

  bool write_trajectory_yaml(std::string & error_reason) const;

  static bool is_stamp_zero(const builtin_interfaces::msg::Time & stamp);
  static std::string to_iso8601_utc(std::chrono::system_clock::time_point tp);

  // Parameters
  std::string joint_state_topic_;
  std::vector<std::string> joint_names_;
  std::string output_yaml_path_;
  bool record_velocity_if_available_{true};
  double min_sample_interval_sec_{0.0};

  // Runtime state
  bool recording_active_{false};
  bool recording_start_initialized_{false};
  rclcpp::Time recording_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_sample_receive_time_{0, 0, RCL_ROS_TIME};
  bool has_last_sample_receive_time_{false};
  std::vector<RecordedSample> samples_;
  size_t dropped_missing_joint_samples_{0};
  size_t dropped_interval_samples_{0};

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_recording_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_and_save_srv_;
};

}  // namespace arm_trajectory_record_replay

#endif  // ARM_TRAJECTORY_RECORD_REPLAY__TRAJECTORY_RECORDER_NODE_HPP_
