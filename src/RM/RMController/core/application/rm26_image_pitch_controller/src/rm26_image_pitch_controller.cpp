#include "rm26_image_pitch_controller/rm26_image_pitch_controller.hpp"

namespace RM_hardware_interface {

controller_interface::CallbackReturn RMRemotePitchController::on_init(){

    try{
        param_listener_ = std::make_shared<rm26_image_pitch_controller::ParamListener>(get_node());
    } catch (const std::exception & e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Exception while initializing parameters: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration RMRemotePitchController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.push_back(params_.pitch_motor + "/velocity");
    config.names.push_back(params_.pitch_motor + "/position");

    return config;
}

controller_interface::InterfaceConfiguration RMRemotePitchController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.push_back(params_.pitch_motor + "/velocity");
    config.names.push_back(params_.pitch_motor + "/position");

    return config;

}

controller_interface::CallbackReturn RMRemotePitchController::on_configure(const rclcpp_lifecycle::State & previous_state) {
    (void)previous_state;
    RCLCPP_INFO(get_node()->get_logger(), "Configuring RMRemotePitchController...");

    // Get parameters
    params_ = param_listener_->get_params();

    // watchdog for remote control messages
    remote_control_watchdog_ = std::make_shared<Watchdog>(params_.timeout);

    remote_control_buffer_ = std::make_shared<realtime_tools::RealtimeBuffer<double>>(0.0);
    // subscriber for remote control messages
    remote_control_subscriber_ = get_node()->create_subscription<rm_message::msg::RemoteControl>(
        params_.remote_control_topic,
        1,
        [this](const rm_message::msg::RemoteControl::SharedPtr msg){ this->remote_control_callback(msg); }
    );
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMRemotePitchController::on_activate(const rclcpp_lifecycle::State & previous_state) {
    (void)previous_state;
    RCLCPP_INFO(get_node()->get_logger(), "Activating RMRemotePitchController...");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMRemotePitchController::on_deactivate(const rclcpp_lifecycle::State & previous_state) {
    (void)previous_state;
    RCLCPP_INFO(get_node()->get_logger(), "Deactivating RMRemotePitchController...");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMRemotePitchController::on_cleanup(const rclcpp_lifecycle::State & previous_state) {
    (void)previous_state;
    RCLCPP_INFO(get_node()->get_logger(), "Cleaning up RMRemotePitchController...");

    remote_control_watchdog_.reset();
    remote_control_buffer_.reset();
    remote_control_subscriber_.reset();

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type RMRemotePitchController::update(const rclcpp::Time & time, const rclcpp::Duration & period) {

    (void)time;
    (void)period;

    auto state_position_optional = state_interfaces_[STATE_POSITION_INDEX].get_optional();

    if(!state_position_optional.has_value()){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "Failed to read state position! skip this update.");
        return controller_interface::return_type::OK;
    }

    double state_position = state_position_optional.value();

    // get the ref
    double ref_velocity = params_.target_velocity;
    double ref_position = state_position;

    if(remote_control_watchdog_->is_triggered()){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "Remote control signal timeout!");
    }
    else{
        double * remote_control_value = remote_control_buffer_->readFromRT();
        if(remote_control_value != nullptr){
            ref_position = (*remote_control_value) + state_position;
        }
        else{
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "No remote control signal received yet!");
        }
    }

    // write the ref
    if(!command_interfaces_[REFERENCE_VELOCITY_INDEX].set_value(ref_velocity)){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "Failed to set reference velocity!");
    }
    if(!command_interfaces_[REFERENCE_POSITION_INDEX].set_value(ref_position)){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "Failed to set reference position!");
    }

    return controller_interface::return_type::OK;
}

double normalize_mouse(int16_t val){
    return static_cast<double>(val) / 32767.0;
}

double normalize_channel(int16_t val){
    return static_cast<double>(val - 1024) / 1320.0;
}

void RMRemotePitchController::remote_control_callback(const rm_message::msg::RemoteControl::SharedPtr msg){

    double remote_control_value = 0.0;
    if((1015 >= msg->chanal1 || msg->chanal1 >= 1030)){
        remote_control_value = normalize_channel(msg->chanal1) * params_.channel_pitch_angle_scale;
    }
    else if(std::abs(msg->mousey) >= 5){
        remote_control_value = normalize_mouse(msg->mousey) * params_.keyboard_pitch_angle_scale;
    }
    else{
        remote_control_value = 0.0;
    }

    remote_control_buffer_->writeFromNonRT(remote_control_value);
    remote_control_watchdog_->reset();

}


    

} // namespace RM_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    RM_hardware_interface::RMRemotePitchController,
    controller_interface::ControllerInterface)
