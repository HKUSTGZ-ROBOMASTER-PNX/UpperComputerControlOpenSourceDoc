#include "rm_connecting_rod_gripper_controller/rm_connecting_rod_gripper_controller.hpp"

#include <algorithm>
#include <cmath>

namespace RM_hardware_interface
{

void RMConnectingRodGripperController::open_callback_(
    const std_msgs::msg::Bool::ConstSharedPtr msg)
{
    if (!msg->data || !core_) {
        return;
    }

    core_->command_open();
}

void RMConnectingRodGripperController::close_callback_(
    const std_msgs::msg::Bool::ConstSharedPtr msg)
{
    if (!msg->data || !core_) {
        return;
    }

    core_->command_close();
}

void RMConnectingRodGripperController::toggle_callback(const std_msgs::msg::Bool::ConstSharedPtr msg){
    if (!msg->data || !core_) {
        return;
    }

    if((core_->state() == GripperState::CLOSED || core_->state() == GripperState::CLOSING)){
        core_->command_open();
    }
    else{
        core_->command_close();
    }

}

void RMConnectingRodGripperController::kp_callback_(
    const std_msgs::msg::Float32::ConstSharedPtr msg)
{
    if (std::isfinite(msg->data)) {
        kp_.store(msg->data, std::memory_order_relaxed);
    }
}

void RMConnectingRodGripperController::ki_callback_(
    const std_msgs::msg::Float32::ConstSharedPtr msg)
{
    if (std::isfinite(msg->data)) {
        ki_.store(msg->data, std::memory_order_relaxed);
    }
}

void RMConnectingRodGripperController::kd_callback_(
    const std_msgs::msg::Float32::ConstSharedPtr msg)
{
    if (std::isfinite(msg->data)) {
        kd_.store(msg->data, std::memory_order_relaxed);
    }
}

void RMConnectingRodGripperController::max_output_callback_(
    const std_msgs::msg::Float32::ConstSharedPtr msg)
{
    if (std::isfinite(msg->data) && msg->data > 0.0F) {
        max_output_.store(msg->data, std::memory_order_relaxed);
    }
}

void RMConnectingRodGripperController::max_integral_callback_(
    const std_msgs::msg::Float32::ConstSharedPtr msg)
{
    if (std::isfinite(msg->data) && msg->data >= 0.0F) {
        max_integral_.store(msg->data, std::memory_order_relaxed);
    }
}

void RMConnectingRodGripperController::static_friction_callback_(
    const std_msgs::msg::Float32::ConstSharedPtr msg)
{
    if (std::isfinite(msg->data)) {
        static_friction_.store(msg->data, std::memory_order_relaxed);
    }
}

void RMConnectingRodGripperController::deadband_callback_(
    const std_msgs::msg::Float32::ConstSharedPtr msg)
{
    if (std::isfinite(msg->data) && msg->data >= 0.0F) {
        deadband_.store(msg->data, std::memory_order_relaxed);
    }
}

}  // namespace RM_hardware_interface
