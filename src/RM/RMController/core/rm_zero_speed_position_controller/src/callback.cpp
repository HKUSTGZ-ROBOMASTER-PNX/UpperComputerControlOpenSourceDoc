#include "rm_zero_speed_position_controller/rm_zero_speed_position_controller.hpp"

namespace RM_hardware_interface {

void RMZeroSpeedPositionController::position_speed_command_callback(
    const rm_controller_interface::msg::PositionSpeedCommand::SharedPtr msg)
{
    command_buffer_.writeFromNonRT(*msg);
    command_received_.store(true, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
    watchdog_->reset();
}

void RMZeroSpeedPositionController::zero_sub_callback_(
    const std_msgs::msg::Bool::SharedPtr msg)
{
    if (msg->data) {
        zero_start_time_ns_.store(get_node()->now().nanoseconds(), std::memory_order_relaxed);
        zero_reach_limit_attempts_.store(0, std::memory_order_relaxed);
        zero_position_sample_initialized_.store(false, std::memory_order_relaxed);
        zero_state_.store(ZERO_STATE::ZERO_INPROGRESS, std::memory_order_relaxed);
    }
}

void RMZeroSpeedPositionController::force_zero_sub_callback_(
    const std_msgs::msg::Bool::SharedPtr msg)
{
    if (msg->data) {
        zero_state_.store(ZERO_STATE::ZERO_FORCE, std::memory_order_relaxed);
    }
}

} // namespace RM_hardware_interface
