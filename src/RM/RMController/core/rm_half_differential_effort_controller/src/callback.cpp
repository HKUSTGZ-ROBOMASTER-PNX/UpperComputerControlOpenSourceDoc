#include "rm_half_differential_effort_controller/rm_half_differential_effort_controller.hpp"

namespace RM_hardware_interface {

void RMHalfDifferentialEffortController::zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg) {
    if (!msg->data) {
        return;
    }
    std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
    zero_start_time_ = this->get_node()->get_clock()->now();
    zero_reach_limit_attempts_ = 0;
    zero_state_.store(ZERO_STATE::ZERO_INPROGRESS);
}

void RMHalfDifferentialEffortController::force_zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg) {
    if (!msg->data) {
        return;
    }

    try {
        roll_motor_circle_counter_->reset(roll_motor_state_position_);
        pitch_motor_circle_counter_->reset(pitch_motor_state_position_);

        roll_state_position_ = zero_roll_position_;
        pitch_state_position_ = zero_pitch_position_;

    } catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_node()->get_logger(), "RMHalfDifferentialEffortController: force zero reset error: %s", e.what());
        zero_state_.store(ZERO_STATE::ZERO_FAIL);
        return;
    }

    enter_post_zero_hold_();
    RCLCPP_INFO(this->get_node()->get_logger(), "RMHalfDifferentialEffortController: force zero success!");
    zero_state_.store(ZERO_STATE::ZERO_OK);
}

void RMHalfDifferentialEffortController::command_sub_callback_(const rm_controller_interface::msg::EndDifferentialEffortCommand::SharedPtr msg) {
    command_buffer_.writeFromNonRT(*msg);
    command_received_.store(true, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
    RCLCPP_DEBUG(this->get_node()->get_logger(), "Received command: roll_effort=%f, pitch_effort=%f", msg->roll_effort, msg->pitch_effort);
    watchdog_->reset();
}

} // namespace RM_hardware_interface