#include "rm_differential_controller/rm_differential_controller.hpp"

namespace RM_hardware_interface{

void RMDifferentialController::zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg){

    if(!msg->data){
        return;
    }
    std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
    zero_start_time_ = this->get_node()->get_clock()->now();
    zero_reach_limit_attempts_ = 0;
    zero_state_.store(ZERO_STATE::ZERO_INPROGRESS);

}

void RMDifferentialController::force_zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg){
    if(!msg->data){
        return;
    }

    zero_state_.store(ZERO_STATE::ZERO_FORCE);

}

void RMDifferentialController::command_sub_callback_(const rm_controller_interface::msg::EndDifferentialCommand::SharedPtr msg){
    last_command_msg_.writeFromNonRT(*msg);
    RCLCPP_DEBUG(this->get_node()->get_logger(), "Received new command: roll_position=%.3f, roll_velocity=%.3f, pitch_position=%.3f, pitch_velocity=%.3f",
                msg->roll_position, msg->roll_velocity, msg->pitch_position, msg->pitch_velocity);
    watchdog_->reset();
}

} // namespace RM_hardware_interface