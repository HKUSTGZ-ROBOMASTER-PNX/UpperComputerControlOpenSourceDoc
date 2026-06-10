#include "rm_rack_pinions_onefixed_controller/rm_rack_pinions_onefixed_controller.hpp"

namespace RM_hardware_interface
{

    void RMRackPinionsOnefixedController::request_control_mode_change_(ControlMode new_mode)
    {
        control_mode_.store(new_mode, std::memory_order_relaxed);
        control_mode_reset_requested_.store(true, std::memory_order_relaxed);
        motion_session_reset_requested_.store(true, std::memory_order_relaxed);
        rise_frame_count_.store(0, std::memory_order_relaxed);
    }

    void RMRackPinionsOnefixedController::rise_sub_callback_(
        const std_msgs::msg::Bool::SharedPtr msg)
    {
        rise_command_latched_.exchange(msg->data, std::memory_order_relaxed);
        if (msg->data) {
            request_control_mode_change_(ControlMode::RISING_PID);
            RCLCPP_INFO(get_node()->get_logger(),
                "RMRackPinionsOnefixedController: received RISING command");
        }
    }

    void RMRackPinionsOnefixedController::down_sub_callback_(
        const std_msgs::msg::Bool::SharedPtr msg)
    {
        down_command_latched_.exchange(msg->data, std::memory_order_relaxed);
        if (msg->data) {
            request_control_mode_change_(ControlMode::DOWN_PID);
            RCLCPP_INFO(get_node()->get_logger(),
              "RMRackPinionsOnefixedController: received DOWN command");
        }
    }

    void RMRackPinionsOnefixedController::zero_sub_callback_(
        const std_msgs::msg::Bool::SharedPtr msg)
    {
        if (!msg->data) {
            return;
        }

        zero_requested_.store(true, std::memory_order_relaxed);
    }

    void RMRackPinionsOnefixedController::force_zero_sub_callback_(
        const std_msgs::msg::Bool::SharedPtr msg)
    {
        if (!msg->data) {
            return;
        }

        force_zero_requested_.store(true, std::memory_order_relaxed);
    }

}  // namespace RM_hardware_interface
