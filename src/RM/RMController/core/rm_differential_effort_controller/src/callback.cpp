#include "rm_differential_effort_controller/rm_differential_effort_controller.hpp"

namespace RM_hardware_interface{

void RMDifferentialEffortController::zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg){
    if(!msg->data){
        return;
    }
    std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
    zero_start_time_ = this->get_node()->get_clock()->now();
    zero_reach_limit_attempts_ = 0;
    zero_state_.store(ZERO_STATE::ZERO_INPROGRESS);

}

void RMDifferentialEffortController::force_zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg){
    if(!msg->data){
        return;
    }

    zero_state_.store(ZERO_STATE::ZERO_FORCE);

}

void RMDifferentialEffortController::command_sub_callback_(const rm_controller_interface::msg::EndDifferentialEffortCommand::SharedPtr msg){
    command_buffer_.writeFromNonRT(*msg);
    command_received_.store(true, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
    RCLCPP_DEBUG(this->get_node()->get_logger(), "Received command: roll_effort=%f, pitch_effort=%f", msg->roll_effort, msg->pitch_effort);
    watchdog_->reset();
}

} // namespace RM_hardware_interface
