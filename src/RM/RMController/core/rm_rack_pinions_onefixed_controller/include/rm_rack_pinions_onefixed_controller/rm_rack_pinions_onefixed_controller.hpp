#ifndef RM_RACK_PINIONS_ONEFIXED_CONTROLLER__RM_RACK_PINIONS_ONEFIXED_CONTROLLER_HPP_
#define RM_RACK_PINIONS_ONEFIXED_CONTROLLER__RM_RACK_PINIONS_ONEFIXED_CONTROLLER_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/int32.hpp"

#include "rm_rack_pinions_onefixed_controller/circle_counter.hpp"
#include "rm_rack_pinions_onefixed_controller/rm_rack_pinions_onefixed_controller_parameters.hpp"
#include "rm_rack_pinions_onefixed_controller/velocity_pid.hpp"

namespace RM_hardware_interface
{

    enum class RackZeroState : int8_t
    {
        ZERO_FAILED = -1,
        ZEROING = 0,
        ZEROED = 1,
        UNZEROED = 2,
    };

    enum class MotionMode : int8_t
    {
        STOPPED = 0,
        HOLDING = 1,
        RISING = 2,
        DOWNING = 3,
        DIRECT_EFFORT = 4,
        ZEROING = 5,
        ERROR = 6,
    };

    enum class ControlMode : int8_t
    {
        CHAINABLE = 0,
        HOLDING = 1,
        RISING_PID = 2,
        DOWN_PID = 3,
        DOWN_SUPPORT_PID = 4,
        DOWN_SUPPORT_HOLD = 5,
    };

    enum class CommandFinalizeMode : int8_t
    {
        NONE = 0,
        PINION_PIPELINE = 1,
        MOTOR_ONLY = 2,
    };

    class RMRackPinionsOnefixedController : public controller_interface::
        ChainableControllerInterface {
public:
        RMRackPinionsOnefixedController();
        ~RMRackPinionsOnefixedController() override = default;

        controller_interface::CallbackReturn on_init() override;
        controller_interface::InterfaceConfiguration command_interface_configuration() const
        override;
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;
        controller_interface::CallbackReturn on_cleanup(
            const rclcpp_lifecycle::State & previous_state) override;
        controller_interface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State & previous_state) override;
        controller_interface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State & previous_state) override;
        controller_interface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State & previous_state) override;
        controller_interface::return_type update_and_write_commands(
            const rclcpp::Time & time, const rclcpp::Duration & period) override;
        std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;
        std::vector<hardware_interface::StateInterface> on_export_state_interfaces() override;
        controller_interface::return_type update_reference_from_subscribers(
            const rclcpp::Time & time, const rclcpp::Duration & period) override;
        bool on_set_chained_mode(bool chained_mode) override;

private:
        using FloatPublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Float32>;
        using BoolPublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Bool>;
        using IntPublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Int8>;
        using Int32Publisher = realtime_tools::RealtimePublisher<std_msgs::msg::Int32>;

        class UpdateCycleGuard {
public:
            UpdateCycleGuard(
                RMRackPinionsOnefixedController & controller,
                bool & should_publish);

            ~UpdateCycleGuard();

private:
            RMRackPinionsOnefixedController & controller_;
            bool & should_publish_;
        };

        void rise_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);
        void down_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);
        void zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);
        void force_zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);
        void request_control_mode_change_(ControlMode new_mode);

        void start_zeroing_(const rclcpp::Time & time);
        bool update_motor_states_();
        void update_exported_state_interfaces_();
        void enter_post_zero_hold_();
        void process_zero_(const rclcpp::Time & time);
        void reset_control_mode_();
        void reset_runtime_flags_();
        void reset_pid_and_stage_state_();
        void apply_pending_mode_reset_(const rclcpp::Time & time);
        void finalize_cycle_command_();
        void reset_motion_timeout_state_();
        void update_motion_timeout_state_(ControlMode control_mode, const rclcpp::Time & time);
        bool is_disable_detection_mode_(ControlMode control_mode) const;
        bool detect_motor_disable_();
        double compute_friction_feedforward_(double target_velocity);
        double compute_velocity_pid_effort_(
            double target_velocity,
            const rclcpp::Duration & period);
        double select_non_chainable_pinion_effort_command_(
            const rclcpp::Time & time,
            const rclcpp::Duration & period);
        void apply_pinion_command_saturation_();
        void apply_motor_command_saturation_();
        void enforce_travel_limits_();
        void write_motor_command_();
        void publish_zero_state_topic_();
        void publish_state_topics_();
        void publish_debug_topics_();
        void publish_bool_(const std::shared_ptr<BoolPublisher> & publisher, bool value);
        void publish_float_(const std::shared_ptr<FloatPublisher> & publisher, double value);
        void publish_int_(const std::shared_ptr<IntPublisher> & publisher, int8_t value);
        void publish_int32_(const std::shared_ptr<Int32Publisher> & publisher, int32_t value);

        static constexpr int EXPORT_PINION_COMMAND_EFFORT_INDEX_ = 0;

        static constexpr int EXPORT_PINION_STATE_POSITION_INDEX_ = 0;
        static constexpr int EXPORT_PINION_STATE_VELOCITY_INDEX_ = 1;
        static constexpr int EXPORT_PINION_STATE_EFFORT_INDEX_ = 2;

        static constexpr int READ_MOTOR_POSITION_INDEX_ = 0;
        static constexpr int READ_MOTOR_VELOCITY_INDEX_ = 1;
        static constexpr int READ_MOTOR_EFFORT_INDEX_ = 2;

        static constexpr int WRITE_MOTOR_EFFORT_INDEX_ = 0;

        std::shared_ptr<rm_rack_pinions_onefixed_controller::ParamListener> param_listener_;
        rm_rack_pinions_onefixed_controller::Params params_;

        std::shared_ptr<CircleCounter> motor_circle_counter_;
        VelocityPid velocity_pid_;

        bool chainable_ = false;
        bool debug_mode_ = false;

        double pinion_radius_ = 0.0;
        double max_pinion_travel_ = 0.0;
        double zero_pinion_position_ = 0.0;
        double zeroing_motor_effort_command_ = 0.0;
        double holding_pinion_effort_ = 0.0;
        uint32_t rise_to_holding_frames_ = 0;
        double rise_target_pinion_velocity_ = 0.0;
        double down_target_pinion_velocity_ = 0.0;
        double rise_timeout_ = 0.0;
        double down_timeout_ = 0.0;
        int disable_detect_frames_ = 3;
        double block_velocity_tolerance_ = 0.0;
        int down_block_detect_frames_ = 1;
        double max_abs_pinion_effort_ = 0.0;
        double max_abs_motor_effort_ = 0.0;
        std::atomic<double> friction_co_{0.0};
        std::atomic<double> static_friction_{0.0};
        std::atomic<double> gravity_pinion_effort_ff_{0.0};
        std::atomic<double> support_pinion_effort_ff_{0.0};

        std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> rise_sub_;
        std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> down_sub_;
        std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> zero_sub_;
        std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> force_zero_sub_;
        std::vector<std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>>>
        tuning_float_subs_;

        CommandFinalizeMode finalize_mode_ = CommandFinalizeMode::NONE;
        std::atomic<ControlMode> control_mode_{ControlMode::HOLDING};
        std::atomic<bool> control_mode_reset_requested_{true};
        std::atomic<bool> motion_session_reset_requested_{false};
        std::atomic<uint32_t> rise_frame_count_{0};

        std::atomic<RackZeroState> zero_state_{RackZeroState::UNZEROED};
        std::atomic<bool> zero_requested_{false};
        std::atomic<bool> force_zero_requested_{false};
        std::atomic<bool> rise_command_latched_{false};
        std::atomic<bool> down_command_latched_{false};
        std::mutex zero_start_time_mutex_;
        rclcpp::Time zero_start_time_;
        int zero_reach_limit_attempts_ = 0;
        double previous_zero_motor_position_ = 0.0;

        double motor_state_position_ = 0.0;
        double motor_state_velocity_ = 0.0;
        double motor_state_effort_ = 0.0;
        double motor_state_expand_position_ = 0.0;
        double motor_linear_position_ = 0.0;
        double motor_command_effort_ = 0.0;

        double pinion_state_position_ = 0.0;
        double pinion_state_velocity_ = 0.0;
        double pinion_state_effort_ = 0.0;
        double pinion_command_effort_ = 0.0;
        double pre_pinion_command_effort_ = 0.0;
        double pre_motor_command_effort_ = 0.0;

        MotionMode current_motion_mode_ = MotionMode::STOPPED;
        bool limit_blocked_ = false;
        bool disable_detection_armed_ = false;
        int32_t disable_detect_counter_ = 0;
        int32_t down_block_counter_ = 0;
        int8_t current_down_stage_ = 0;
        double current_target_pinion_velocity_ = 0.0;
        double current_friction_ff_ = 0.0;
        double current_friction_viscous_term_ = 0.0;
        double current_friction_static_term_ = 0.0;
        double current_gravity_ff_ = 0.0;
        double current_support_ff_ = 0.0;
        VelocityPid::DebugState current_pid_debug_{};
        bool rise_timeout_active_ = false;
        bool down_timeout_active_ = false;
        rclcpp::Time rise_start_time_;
        rclcpp::Time down_start_time_;

        std::shared_ptr<IntPublisher> zero_state_pub_;
        std::shared_ptr<IntPublisher> state_pub_;

        std::shared_ptr<IntPublisher> debug_motion_mode_pub_;
        std::shared_ptr<FloatPublisher> debug_pinion_command_effort_pub_;
        std::shared_ptr<FloatPublisher> debug_motor_state_effort_pub_;
        std::shared_ptr<FloatPublisher> debug_motor_command_effort_pub_;
        std::shared_ptr<FloatPublisher> debug_motor_expand_position_pub_;
        std::shared_ptr<FloatPublisher> debug_motor_linear_position_pub_;
        std::shared_ptr<FloatPublisher> debug_pinion_position_pub_;
        std::shared_ptr<FloatPublisher> debug_pinion_velocity_pub_;
        std::shared_ptr<FloatPublisher> debug_pinion_effort_pub_;
        std::shared_ptr<BoolPublisher> debug_limit_blocked_pub_;
        std::shared_ptr<FloatPublisher> debug_target_pinion_velocity_pub_;
        std::shared_ptr<FloatPublisher> debug_friction_ff_pub_;
        std::shared_ptr<FloatPublisher> debug_friction_viscous_term_pub_;
        std::shared_ptr<FloatPublisher> debug_friction_static_term_pub_;
        std::shared_ptr<FloatPublisher> debug_gravity_ff_pub_;
        std::shared_ptr<FloatPublisher> debug_support_ff_pub_;
        std::shared_ptr<IntPublisher> debug_down_stage_pub_;
        std::shared_ptr<Int32Publisher> debug_down_block_counter_pub_;
        std::shared_ptr<FloatPublisher> debug_pid_error_pub_;
        std::shared_ptr<FloatPublisher> debug_pid_p_term_pub_;
        std::shared_ptr<FloatPublisher> debug_pid_i_term_pub_;
        std::shared_ptr<FloatPublisher> debug_pid_d_term_pub_;
        std::shared_ptr<FloatPublisher> debug_pid_output_pub_;
        std::shared_ptr<FloatPublisher> debug_pid_integral_state_pub_;
    };

}  // namespace RM_hardware_interface

#endif  // RM_RACK_PINIONS_ONEFIXED_CONTROLLER__RM_RACK_PINIONS_ONEFIXED_CONTROLLER_HPP_
