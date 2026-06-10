#include "rm_lead_screw_gripper_controller/rm_lead_screw_gripper_controller.hpp"

namespace RM_hardware_interface {

void RMLeadScrewGripperController::open_command_callback_(
    const std_msgs::msg::Bool::ConstSharedPtr msg) {
    if (!msg->data) return;

    // 转换到张开状态
    gripper_state_.store(GRIPPER_STATE::OPENING);
    
    // 重置张开检测计数器
    open_stall_counter_ = 0;
    
    if(gripper_state_ != GRIPPER_STATE::OPENING){
        gripper_state_.store(GRIPPER_STATE::OPENING);
        RCLCPP_INFO_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 500, 
                            "Open command received, entering OPENING state");
    }

}

void RMLeadScrewGripperController::close_command_callback_(
    const std_msgs::msg::Bool::ConstSharedPtr msg) {
    if (!msg->data) return;

    // 转换到夹紧状态
    gripper_state_.store(GRIPPER_STATE::CLOSING);
    
    // 重置夹紧检测计数器
    close_stall_counter_ = 0;

    if(gripper_state_ != GRIPPER_STATE::CLOSING){
        gripper_state_.store(GRIPPER_STATE::CLOSING);
        RCLCPP_INFO_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 500, 
                            "Close command received, entering CLOSING state");
    }
}

void RMLeadScrewGripperController::effort_command_callback_(
    const std_msgs::msg::Float64::ConstSharedPtr msg) {
    // 写入实时缓冲区
    effort_command_buffer_.writeFromNonRT(msg->data);
    
    if(gripper_state_ != GRIPPER_STATE::IDLE){
        gripper_state_.store(GRIPPER_STATE::IDLE);
        RCLCPP_INFO_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 500, 
                            "Effort command received: %.3f, entering IDLE state", msg->data);
    }

    // 重置看门狗
    watch_dog_->reset();
}

void RMLeadScrewGripperController::zero_callback_(
    const std_msgs::msg::Bool::ConstSharedPtr msg) {
    if(!msg->data) return;

    zero_state_.store(ZERO_STATE::ZERO_INPROGRESS);
    zero_commanded_.store(true);
    RCLCPP_INFO_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 100, "Zero procedure triggered");

}

void RMLeadScrewGripperController::force_zero_callback_(
    const std_msgs::msg::Bool::ConstSharedPtr msg) {
    if(!msg->data) return;

    zero_state_.store(ZERO_STATE::ZERO_FORCE);
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 100, "Force zero procedure triggered");
}

}  // namespace RM_hardware_interface
