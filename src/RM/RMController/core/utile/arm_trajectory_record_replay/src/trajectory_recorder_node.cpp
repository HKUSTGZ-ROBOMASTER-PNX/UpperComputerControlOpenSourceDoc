#include "arm_trajectory_record_replay/trajectory_recorder_node.hpp"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <functional>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include "rclcpp/qos.hpp"

namespace arm_trajectory_record_replay
{

namespace
{
std::string yaml_single_quote(const std::string & input)
{
  std::string output;
  output.reserve(input.size() + 2);
  output.push_back('\'');
  for (const char ch : input) {
    if (ch == '\'') {
      output.append("''");
    } else {
      output.push_back(ch);
    }
  }
  output.push_back('\'');
  return output;
}

void write_double_sequence(std::ostream & os, const std::vector<double> & values)
{
  os << '[';
  for (size_t i = 0; i < values.size(); ++i) {
    if (i > 0) {
      os << ", ";
    }
    os << std::setprecision(17) << values[i];
  }
  os << ']';
}
}  // namespace

TrajectoryRecorderNode::TrajectoryRecorderNode(const rclcpp::NodeOptions & options)
: Node("trajectory_recorder", options)
{
  load_parameters();
  validate_parameters();

  joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    joint_state_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&TrajectoryRecorderNode::joint_state_callback, this, std::placeholders::_1));

  start_recording_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/start_recording",
    std::bind(
      &TrajectoryRecorderNode::handle_start_recording,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  stop_and_save_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/stop_and_save",
    std::bind(
      &TrajectoryRecorderNode::handle_stop_and_save,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  RCLCPP_INFO(
    get_logger(),
    "TrajectoryRecorder initialized: topic=%s, joints=%zu, output=%s, record_velocity=%s, min_sample_interval=%.6f",
    joint_state_topic_.c_str(),
    joint_names_.size(),
    output_yaml_path_.c_str(),
    record_velocity_if_available_ ? "true" : "false",
    min_sample_interval_sec_);
}

void TrajectoryRecorderNode::load_parameters()
{
  declare_parameter<std::string>("joint_state_topic", "/joint_states");
  declare_parameter<std::vector<std::string>>("joint_names", std::vector<std::string>{});
  declare_parameter<std::string>("output_yaml_path", "/tmp/recorded_trajectory.yaml");
  declare_parameter<bool>("record_velocity_if_available", true);
  declare_parameter<double>("min_sample_interval_sec", 0.0);

  get_parameter("joint_state_topic", joint_state_topic_);
  get_parameter("joint_names", joint_names_);
  get_parameter("output_yaml_path", output_yaml_path_);
  get_parameter("record_velocity_if_available", record_velocity_if_available_);
  get_parameter("min_sample_interval_sec", min_sample_interval_sec_);
}

void TrajectoryRecorderNode::validate_parameters() const
{
  if (joint_state_topic_.empty()) {
    throw std::runtime_error("Parameter 'joint_state_topic' must not be empty");
  }
  if (joint_names_.empty()) {
    throw std::runtime_error("Parameter 'joint_names' must not be empty");
  }
  if (output_yaml_path_.empty()) {
    throw std::runtime_error("Parameter 'output_yaml_path' must not be empty");
  }
  if (min_sample_interval_sec_ < 0.0) {
    throw std::runtime_error("Parameter 'min_sample_interval_sec' must be >= 0.0");
  }

  std::unordered_set<std::string> seen;
  for (const auto & name : joint_names_) {
    if (name.empty()) {
      throw std::runtime_error("Parameter 'joint_names' contains empty joint name");
    }
    if (!seen.insert(name).second) {
      throw std::runtime_error("Parameter 'joint_names' contains duplicate joint name: " + name);
    }
  }
}

void TrajectoryRecorderNode::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!recording_active_) {
    return;
  }

  const rclcpp::Time receive_time = now();
  if (min_sample_interval_sec_ > 0.0 && has_last_sample_receive_time_) {
    const double dt = (receive_time - last_sample_receive_time_).seconds();
    if (dt < min_sample_interval_sec_) {
      ++dropped_interval_samples_;
      return;
    }
  }

  RecordedSample sample;
  std::string error_reason;
  if (!extract_joint_ordered_sample(*msg, sample, error_reason)) {
    ++dropped_missing_joint_samples_;
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Drop sample: %s",
      error_reason.c_str());
    return;
  }

  const rclcpp::Time sample_time = is_stamp_zero(msg->header.stamp) ? receive_time : rclcpp::Time(msg->header.stamp);
  if (!recording_start_initialized_) {
    recording_start_time_ = sample_time;
    recording_start_initialized_ = true;
  }

  double time_from_start = (sample_time - recording_start_time_).seconds();
  if (time_from_start < 0.0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Observed negative time_from_start (%.6f). Clamping to 0.0.",
      time_from_start);
    time_from_start = 0.0;
  }

  if (!samples_.empty() && time_from_start < samples_.back().time_from_start_sec) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Non-monotonic sample timestamp %.6f < %.6f. Clamping to previous.",
      time_from_start,
      samples_.back().time_from_start_sec);
    time_from_start = samples_.back().time_from_start_sec;
  }

  sample.time_from_start_sec = time_from_start;
  samples_.push_back(std::move(sample));

  last_sample_receive_time_ = receive_time;
  has_last_sample_receive_time_ = true;
}

void TrajectoryRecorderNode::handle_start_recording(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;

  if (recording_active_) {
    response->success = false;
    response->message = "recording is already active";
    return;
  }

  samples_.clear();
  dropped_missing_joint_samples_ = 0;
  dropped_interval_samples_ = 0;
  recording_start_initialized_ = false;
  has_last_sample_receive_time_ = false;
  recording_active_ = true;

  response->success = true;
  response->message = "recording started";
  RCLCPP_INFO(get_logger(), "Recording started. Waiting for samples on %s", joint_state_topic_.c_str());
}

void TrajectoryRecorderNode::handle_stop_and_save(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;

  if (!recording_active_) {
    response->success = false;
    response->message = "recording is not active";
    return;
  }

  recording_active_ = false;

  if (samples_.empty()) {
    response->success = false;
    response->message = "no valid samples collected; file not written";
    RCLCPP_WARN(get_logger(), "Stop requested but no valid samples were recorded");
    return;
  }

  std::string error_reason;
  if (!write_trajectory_yaml(error_reason)) {
    response->success = false;
    response->message = "failed to save trajectory YAML: " + error_reason;
    RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    return;
  }

  std::ostringstream oss;
  oss << "saved " << samples_.size() << " samples to " << output_yaml_path_
      << " (dropped_missing_joint=" << dropped_missing_joint_samples_
      << ", dropped_interval=" << dropped_interval_samples_ << ")";

  response->success = true;
  response->message = oss.str();
  RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
}

bool TrajectoryRecorderNode::extract_joint_ordered_sample(
  const sensor_msgs::msg::JointState & msg,
  RecordedSample & sample,
  std::string & error_reason) const
{
  if (msg.name.empty()) {
    error_reason = "joint_states name field is empty";
    return false;
  }

  if (msg.position.empty()) {
    error_reason = "joint_states position field is empty";
    return false;
  }

  std::unordered_map<std::string, size_t> index_by_name;
  index_by_name.reserve(msg.name.size());
  for (size_t i = 0; i < msg.name.size(); ++i) {
    if (index_by_name.find(msg.name[i]) == index_by_name.end()) {
      index_by_name.emplace(msg.name[i], i);
    }
  }

  std::vector<size_t> source_indices;
  source_indices.reserve(joint_names_.size());
  sample.positions.clear();
  sample.positions.reserve(joint_names_.size());

  for (const auto & joint_name : joint_names_) {
    const auto it = index_by_name.find(joint_name);
    if (it == index_by_name.end()) {
      error_reason = "required joint missing in sample: " + joint_name;
      return false;
    }

    const size_t idx = it->second;
    if (idx >= msg.position.size()) {
      error_reason = "position vector missing index for joint: " + joint_name;
      return false;
    }

    source_indices.push_back(idx);
    sample.positions.push_back(msg.position[idx]);
  }

  sample.velocities.reset();
  if (record_velocity_if_available_ && !msg.velocity.empty()) {
    bool all_velocity_available = true;
    for (const size_t idx : source_indices) {
      if (idx >= msg.velocity.size()) {
        all_velocity_available = false;
        break;
      }
    }

    if (all_velocity_available) {
      std::vector<double> velocities;
      velocities.reserve(source_indices.size());
      for (const size_t idx : source_indices) {
        velocities.push_back(msg.velocity[idx]);
      }
      sample.velocities = std::move(velocities);
    }
  }

  return true;
}

bool TrajectoryRecorderNode::write_trajectory_yaml(std::string & error_reason) const
{
  try {
    const std::filesystem::path output_path(output_yaml_path_);
    const std::filesystem::path parent = output_path.parent_path();
    if (!parent.empty()) {
      std::filesystem::create_directories(parent);
    }

    std::ofstream output_stream(output_yaml_path_, std::ios::out | std::ios::trunc);
    if (!output_stream.is_open()) {
      error_reason = "cannot open file for writing: " + output_yaml_path_;
      return false;
    }

    output_stream << "format_version: 1\n";
    output_stream << "joint_names:\n";
    for (const auto & joint_name : joint_names_) {
      output_stream << "  - " << yaml_single_quote(joint_name) << '\n';
    }
    output_stream << "source_topic: " << yaml_single_quote(joint_state_topic_) << '\n';
    output_stream << "recorded_at: " << yaml_single_quote(to_iso8601_utc(std::chrono::system_clock::now())) << '\n';
    output_stream << "points:\n";

    for (const auto & sample : samples_) {
      output_stream << "  - time_from_start: " << std::setprecision(17) << sample.time_from_start_sec << '\n';
      output_stream << "    positions: ";
      write_double_sequence(output_stream, sample.positions);
      output_stream << '\n';

      if (sample.velocities.has_value()) {
        output_stream << "    velocities: ";
        write_double_sequence(output_stream, sample.velocities.value());
        output_stream << '\n';
      }
    }

    output_stream.flush();
    if (!output_stream.good()) {
      error_reason = "failed while writing file: " + output_yaml_path_;
      return false;
    }

    return true;
  } catch (const std::exception & e) {
    error_reason = e.what();
    return false;
  }
}

bool TrajectoryRecorderNode::is_stamp_zero(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}

std::string TrajectoryRecorderNode::to_iso8601_utc(std::chrono::system_clock::time_point tp)
{
  const auto duration_since_epoch = tp.time_since_epoch();
  const auto seconds_since_epoch = std::chrono::duration_cast<std::chrono::seconds>(duration_since_epoch);
  const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(
    duration_since_epoch - seconds_since_epoch);

  const std::time_t time_t_value = std::chrono::system_clock::to_time_t(tp);
  std::tm tm_utc{};
#if defined(_WIN32)
  gmtime_s(&tm_utc, &time_t_value);
#else
  gmtime_r(&time_t_value, &tm_utc);
#endif

  std::ostringstream oss;
  oss << std::put_time(&tm_utc, "%Y-%m-%dT%H:%M:%S")
      << '.' << std::setw(3) << std::setfill('0') << millis.count() << 'Z';
  return oss.str();
}

}  // namespace arm_trajectory_record_replay
