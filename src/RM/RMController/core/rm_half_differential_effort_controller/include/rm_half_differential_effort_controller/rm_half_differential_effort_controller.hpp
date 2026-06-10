#ifndef RM_HALF_DIFFERENTIAL_EFFORT_CONTROLLER_HPP_
#define RM_HALF_DIFFERENTIAL_EFFORT_CONTROLLER_HPP_

#include <chrono>
#include <cmath>
#include <atomic>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>
#include <mutex>

#include "controller_interface/chainable_controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int8.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/timer.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "rm_controller_interface/msg/end_differential_effort_command.hpp"

#include "rm_half_differential_effort_controller/rm_half_differential_effort_controller_parameters.hpp"
#include "rm_half_differential_effort_controller/circle_counter.hpp"

#include "rm_watch_dog/rm_watch_dog.hpp"

namespace RM_hardware_interface {

enum class ZERO_STATE {
    ZERO_FAIL = -1,
    ZERO_INPROGRESS = 0,
    ZERO_OK = 1,
};

class RMHalfDifferentialEffortController : public controller_interface::ChainableControllerInterface {
public:
    RMHalfDifferentialEffortController();
    ~RMHalfDifferentialEffortController() = default;

    controller_interface::CallbackReturn on_init() override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::return_type update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    std::vector<hardware_interface::StateInterface> on_export_state_interfaces() override;

    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    bool on_set_chained_mode(bool chained_mode) override;

private:
    std::shared_ptr<rm_half_differential_effort_controller::ParamListener> param_listener_;
    rm_half_differential_effort_controller::Params params_;

    std::shared_ptr<CircleCounter> roll_motor_circle_counter_;
    std::shared_ptr<CircleCounter> pitch_motor_circle_counter_;

    bool chainable_ = false;

    double k_roll_;
    double k_pitch_;
    double k_pitch_roll_radius_;

    bool inverse_roll_;
    bool inverse_pitch_;

    double roll_joint_torque_transfer_coefficient_;
    double pitch_joint_torque_transfer_coefficient_;

    int zero_reach_limit_attempts_ = 0;

    std::atomic<ZERO_STATE> zero_state_{ZERO_STATE::ZERO_FAIL};

    double zero_effort_roll_motor_;
    double zero_effort_pitch_motor_;

    bool zero_enable_check_enabled_;
    double zero_roll_motor_enable_effort_threshold_;
    double zero_pitch_motor_enable_effort_threshold_;

    double zero_roll_position_;
    double zero_pitch_position_;

    double previous_zero_roll_motor_position_ = 0.0;
    double previous_zero_pitch_motor_position_ = 0.0;

    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> zero_sub_;
    void zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> force_zero_sub_;
    void force_zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);

    std::mutex zero_start_time_mutex_;
    rclcpp::Time zero_start_time_;

    std::atomic<bool> zero_state_has_subscribers_cache_{false};
    rclcpp::TimerBase::SharedPtr subscription_refresh_timer_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr zero_state_raw_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>> zero_state_pub_;

    std::shared_ptr<rclcpp::Subscription<rm_controller_interface::msg::EndDifferentialEffortCommand>> command_sub_;
    void command_sub_callback_(const rm_controller_interface::msg::EndDifferentialEffortCommand::SharedPtr msg);

    realtime_tools::RealtimeBuffer<rm_controller_interface::msg::EndDifferentialEffortCommand> command_buffer_;
    std::atomic<bool> command_received_{false};
    std::atomic<bool> wait_for_fresh_command_after_zero_{false};
    std::shared_ptr<RM_hardware_interface::Watchdog> watchdog_;

    bool debug_mode_ = false;

    double roll_motor_state_position_ = 0.0;
    double roll_motor_state_velocity_ = 0.0;
    double roll_motor_state_effort_ = 0.0;
    double pitch_motor_state_position_ = 0.0;
    double pitch_motor_state_velocity_ = 0.0;
    double pitch_motor_state_effort_ = 0.0;
    double roll_motor_state_velocity_low_pass_coefficient_ = 1.0;
    double pitch_motor_state_velocity_low_pass_coefficient_ = 1.0;
    bool roll_motor_state_velocity_filter_initialized_ = false;
    bool pitch_motor_state_velocity_filter_initialized_ = false;
    double roll_motor_command_effort_ = 0.0;
    double pitch_motor_command_effort_ = 0.0;
    double roll_motor_expand_position_ = 0.0;
    double pitch_motor_expand_position_ = 0.0;

    double roll_state_position_ = 0.0;
    double roll_state_velocity_ = 0.0;
    double roll_state_effort_ = 0.0;
    double pitch_state_position_ = 0.0;
    double pitch_state_velocity_ = 0.0;
    double pitch_state_effort_ = 0.0;
    double roll_command_effort_ = 0.0;
    double pitch_command_effort_ = 0.0;
    double max_roll_motor_effort_command_ = 0.0;
    double max_pitch_motor_effort_command_ = 0.0;

    bool update_motor_states_();

    const int EXPORT_ROLL_COMMAND_EFFORT_INDEX_ = 0;
    const int EXPORT_PITCH_COMMAND_EFFORT_INDEX_ = 1;

    const int EXPORT_ROLL_STATE_POSITION_INDEX_ = 0;
    const int EXPORT_ROLL_STATE_VELOCITY_INDEX_ = 1;
    const int EXPORT_ROLL_STATE_EFFORT_INDEX_ = 2;
    const int EXPORT_PITCH_STATE_POSITION_INDEX_ = 3;
    const int EXPORT_PITCH_STATE_VELOCITY_INDEX_ = 4;
    const int EXPORT_PITCH_STATE_EFFORT_INDEX_ = 5;

    const int READ_ROLL_MOTOR_POSITION_INDEX_ = 0;
    const int READ_ROLL_MOTOR_VELOCITY_INDEX_ = 1;
    const int READ_ROLL_MOTOR_EFFORT_INDEX_ = 2;
    const int READ_PITCH_MOTOR_POSITION_INDEX_ = 3;
    const int READ_PITCH_MOTOR_VELOCITY_INDEX_ = 4;
    const int READ_PITCH_MOTOR_EFFORT_INDEX_ = 5;

    const int WRITE_ROLL_MOTOR_EFFORT_INDEX_ = 0;
    const int WRITE_PITCH_MOTOR_EFFORT_INDEX_ = 1;
    static constexpr unsigned int RT_INTERFACE_MAX_TRIES = 10;

    controller_interface::return_type process_zero_(const rclcpp::Time & time, const rclcpp::Duration & period);
    controller_interface::return_type process_command_(const rclcpp::Time & time, const rclcpp::Duration & period);
    controller_interface::return_type process_zero_failure_(const rclcpp::Time & time, const rclcpp::Duration & period);

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_time_loop_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_callinterval_pub_;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_motor_state_position_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_motor_state_velocity_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_motor_state_effort_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_motor_state_position_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_motor_state_velocity_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_motor_state_effort_pub_;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_motor_expand_position_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_motor_expand_position_pub_;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_motor_command_effort_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_motor_command_effort_pub_;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_joint_state_position_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_joint_state_velocity_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_joint_state_effort_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_joint_state_position_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_joint_state_velocity_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_joint_state_effort_pub_;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_joint_command_effort_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_joint_command_effort_pub_;

    void publish_debug_info_();

    void enter_post_zero_hold_();
    void apply_motor_command_saturation_();
    void reset_velocity_filters_();
    void refresh_subscription_caches_();
    double low_pass_filter_velocity_(double input, double coefficient, double & filtered_state, bool & initialized) const;
};

} // namespace RM_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RMHalfDifferentialEffortController, controller_interface::ChainableControllerInterface);

#endif // RM_HALF_DIFFERENTIAL_EFFORT_CONTROLLER_HPP_
