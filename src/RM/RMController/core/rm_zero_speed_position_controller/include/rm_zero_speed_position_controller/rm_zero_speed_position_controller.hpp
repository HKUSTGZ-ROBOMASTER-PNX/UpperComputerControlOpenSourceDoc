#pragma once

// Standard library includes
#include <chrono>
#include <cmath>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// ROS2 includes
#include "controller_interface/chainable_controller_interface.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int8.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"

// RM includes
#include "rm_controller_interface/msg/position_speed_command.hpp"
#include "rm_zero_speed_position_controller/rm_zero_speed_position_controller_parameters.hpp"
#include "rm_zero_speed_position_controller/rm_zero_speed_pid.hpp"
#include "rm_zero_speed_position_controller/circle_counter.hpp"
#include "rm_watch_dog/rm_watch_dog.hpp"

namespace RM_hardware_interface {

// Zero-reset state machine
enum class ZERO_STATE {
    ZERO_FAIL = -1,
    ZERO_INPROGRESS = 0,
    ZERO_OK = 1,
    ZERO_FORCE = 2,
    INTERNAL_READ_ERROR = 3,
};

// Control mode
enum class ControlMode {
    POSITION_SPEED,
    ONLY_SPEED,
};

class RMZeroSpeedPositionController : public controller_interface::ChainableControllerInterface {
public:
    RMZeroSpeedPositionController();
    ~RMZeroSpeedPositionController() = default;

    // Lifecycle
    controller_interface::CallbackReturn on_init() override;
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

    // Chainable interface
    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;
    std::vector<hardware_interface::StateInterface> on_export_state_interfaces() override;
    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    bool on_set_chained_mode(bool chained_mode) override;

    // Control loop
    controller_interface::return_type update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    // Interface indices — command
    const int EFFORT_COMMAND_INDEX = 0;
    // Interface indices — state
    const int SPEED_STATE_INDEX = 0;
    const int POSITION_STATE_INDEX = 1;
    const int EFFORT_STATE_INDEX = 2;
    // Interface indices — chainable ref
    const int CHAINED_SPEED_COMMAND_INDEX = 0;
    const int CHAINED_POSITION_COMMAND_INDEX = 1;

    // Interface indices — exported state
    const int EXPORTED_STATE_POSITION_INDEX = 0;
    const int EXPORTED_STATE_VELOCITY_INDEX = 1;
    const int EXPORTED_STATE_EFFORT_INDEX = 2;

    // Parameters
    std::shared_ptr<rm_zero_speed_position_controller::ParamListener> param_listener_;
    rm_zero_speed_position_controller::Params params_;

    // Chainable mode
    bool chainable_ = false;

    // Watchdog
    std::shared_ptr<Watchdog> watchdog_;
    bool reference_timeout_enabled_ = true;

    // PID controllers (position loop + speed loop)
    std::shared_ptr<ZSPidController> position_pid_;
    std::shared_ptr<ZSPidController> speed_pid_;

    // Command handling
    std::shared_ptr<rclcpp::Subscription<rm_controller_interface::msg::PositionSpeedCommand>> command_subscriber_;
    realtime_tools::RealtimeBuffer<rm_controller_interface::msg::PositionSpeedCommand> command_buffer_;
    std::atomic<bool> command_received_{false};
    std::atomic<bool> wait_for_fresh_command_after_zero_{false};
    void position_speed_command_callback(const rm_controller_interface::msg::PositionSpeedCommand::SharedPtr msg);

    // State publishers (topic: ~/{motor_name}/state/XXX)
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> motor_position_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> motor_velocity_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> motor_effort_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> ref_position_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> ref_velocity_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> ref_effort_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> pos_pid_p_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> pos_pid_i_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> pos_pid_d_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> pos_pid_output_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> vel_pid_p_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> vel_pid_i_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> vel_pid_d_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> vel_pid_output_pub_;

    // Motor state
    double current_position_ = 0.0;
    double current_motor_position_ = 0.0;
    double current_speed_ = 0.0;
    double current_effort_ = 0.0;
    double position_command_ = 0.0;
    double speed_command_ = 0.0;
    double effort_command_ = 0.0;
    double pos_max_ = 6.283185307179586;
    double pos_min_ = 0.0;
    double max_journey_ = 6.283185307179586;
    double previous_ref_position_ = 0.0;
    bool motor_enabled_ = false;
    ControlMode control_mode_ = ControlMode::POSITION_SPEED;

    // Zero-reset
    std::atomic<int> zero_reach_limit_attempts_{0};
    std::atomic<ZERO_STATE> zero_state_{ZERO_STATE::ZERO_FAIL};
    std::shared_ptr<CircleCounter> circle_counter_;
    double previous_zero_motor_position_ = 0.0;
    std::atomic<bool> zero_position_sample_initialized_{false};
    std::vector<double> state_interfaces_values_;
    std::atomic<int64_t> zero_start_time_ns_{0};
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> zero_sub_;
    void zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> force_zero_sub_;
    void force_zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>> zero_state_pub_;

    // Debug
    bool debug_mode_ = false;

    // Private methods
    bool update_states_();
    bool set_effort_command_(double effort, const char * failure_message);
    controller_interface::return_type process_zero_(const rclcpp::Time & time, const rclcpp::Duration & period);
    controller_interface::return_type process_force_zero_(const rclcpp::Time & time, const rclcpp::Duration & period);
    controller_interface::return_type process_zero_failure_(const rclcpp::Time & time, const rclcpp::Duration & period);
    controller_interface::return_type process_internal_read_error_(const rclcpp::Time & time, const rclcpp::Duration & period);
    void enter_post_zero_hold_();
    double compute_friction_compensation(double velocity);
    void publish_debug_info_();
};

} // namespace RM_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RMZeroSpeedPositionController, controller_interface::ChainableControllerInterface)
