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
#include "controller_interface/controller_interface.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int8.hpp"
#include "rm_message/msg/remote_control.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"

// RM includes
#include "rm26_image_pitch_controller/rm26_image_pitch_controller_parameters.hpp"
#include "rm_watch_dog/rm_watch_dog.hpp"

namespace RM_hardware_interface {

class RMRemotePitchController : public controller_interface::ControllerInterface {
public:
    RMRemotePitchController() = default;
    ~RMRemotePitchController() = default;

    // Lifecycle
    controller_interface::CallbackReturn on_init() override;
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

    // Control loop
    controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:

    const int STATE_VELOCITY_INDEX = 0;
    const int STATE_POSITION_INDEX = 1;
    const int REFERENCE_VELOCITY_INDEX = 0;
    const int REFERENCE_POSITION_INDEX = 1;

    // Parameters
    std::shared_ptr<rm26_image_pitch_controller::ParamListener> param_listener_;
    rm26_image_pitch_controller::Params params_;

    // Subscribers
    rclcpp::Subscription<rm_message::msg::RemoteControl>::SharedPtr remote_control_subscriber_;
    void remote_control_callback(const rm_message::msg::RemoteControl::SharedPtr msg);
    std::shared_ptr<Watchdog> remote_control_watchdog_;
    std::shared_ptr<realtime_tools::RealtimeBuffer<double>> remote_control_buffer_;

};

} // namespace RM_hardware_interface