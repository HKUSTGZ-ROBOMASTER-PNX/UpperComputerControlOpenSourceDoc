#include <chrono>

#include "rm_super_cap_interface/rm_super_cap_interface.hpp"

namespace RM_hardware_interface{

CanProcessResult RMSuperCap::read(const struct can_frame& frame){

    if(frame.can_id != can_id){
        return CanProcessResult::NOT_FOR_ME;
    }

    if(frame.can_dlc < sizeof(SuperCapFdbStruct)){
        RCLCPP_ERROR(*get_logger(), "Received CAN frame with insufficient data length for SuperCapFdbStruct with can_id: 0x%X size %d", frame.can_id, frame.can_dlc);
        return CanProcessResult::SUCCESS;
    }

    auto start_time = std::chrono::high_resolution_clock::now();

    SuperCapFdbStruct fdb_data;
    memcpy(&fdb_data, frame.data, sizeof(SuperCapFdbStruct));

    export_state_buffer_[STATE_CAP_STATE] = static_cast<double>(fdb_data.cap_state_fdb);
    export_state_buffer_[STATE_CAP_VOLTAGE] = static_cast<double>(fdb_data.cap_voltage_x5) * 0.2;
    export_state_buffer_[STATE_INPUT_POWER] = static_cast<double>(fdb_data.input_power_x100) * 0.01;
    export_state_buffer_[STATE_CAP_POWER] = static_cast<double>(fdb_data.cap_power_x100) * 0.01;

    if(debug_){
        if(state_cap_state_pub_ && state_cap_state_pub_->trylock()){
            state_cap_state_pub_->msg_.data = static_cast<float>(export_state_buffer_[STATE_CAP_STATE]);
            state_cap_state_pub_->unlockAndPublish();
        }
        if(state_cap_voltage_pub_ && state_cap_voltage_pub_->trylock()){
            state_cap_voltage_pub_->msg_.data = static_cast<float>(export_state_buffer_[STATE_CAP_VOLTAGE]);
            state_cap_voltage_pub_->unlockAndPublish();
        }
        if(state_input_power_pub_ && state_input_power_pub_->trylock()){
            state_input_power_pub_->msg_.data = static_cast<float>(export_state_buffer_[STATE_INPUT_POWER]);
            state_input_power_pub_->unlockAndPublish();
        }
        if(state_cap_power_pub_ && state_cap_power_pub_->trylock()){
            state_cap_power_pub_->msg_.data = static_cast<float>(export_state_buffer_[STATE_CAP_POWER]);
            state_cap_power_pub_->unlockAndPublish();
        }
        auto end = std::chrono::high_resolution_clock::now();
        float read_loop_time = std::chrono::duration<float, std::milli>(end - start_time).count();
        if(read_loop_time_pub_ && read_loop_time_pub_->trylock()){
            read_loop_time_pub_->msg_.data = read_loop_time;
            read_loop_time_pub_->unlockAndPublish();
        }
    }

    return CanProcessResult::SUCCESS;
}

hardware_interface::return_type RMSuperCap::write(std::unordered_map<uint32_t, struct can_frame>& frames) {

    auto start_time = std::chrono::high_resolution_clock::now();

    SuperCapSetStruct set_data;
    set_data.cap_state_set = 1;
    set_data.fly_extra_set = static_cast<uint8_t>(export_command_buffer_[COMMAND_FLY_EXTRA]);
    set_data.power_limit_set = power_limit_;
    set_data.raw_power_limit = 0; // seem no use
    set_data.battery_consumption = static_cast<uint8_t>(export_command_buffer_[COMMAND_BATTERY_CONSUMPTION]);

    struct can_frame frame;
    frame.can_id = send_can_id;
    frame.can_dlc = sizeof(SuperCapSetStruct);
    memcpy(frame.data, &set_data, sizeof(SuperCapSetStruct));

    frames.insert_or_assign(frame.can_id, frame);

    if(debug_){
        if(command_fly_extra_pub_ && command_fly_extra_pub_->trylock()){
            command_fly_extra_pub_->msg_.data = static_cast<float>(export_command_buffer_[COMMAND_FLY_EXTRA]);
            command_fly_extra_pub_->unlockAndPublish();
        }
        auto end = std::chrono::high_resolution_clock::now();
        float write_loop_time = std::chrono::duration<float, std::milli>(end - start_time).count();
        if(write_loop_time_pub_ && write_loop_time_pub_->trylock()){
            write_loop_time_pub_->msg_.data = write_loop_time;
            write_loop_time_pub_->unlockAndPublish();
        }
    }

    return hardware_interface::return_type::OK;

}

std::vector<hardware_interface::StateInterface> RMSuperCap::export_state_interfaces(){

    std::vector<hardware_interface::StateInterface> state_interfaces;

    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            get_name(),
            STATE_CAP_STATE_NAME,
            &export_state_buffer_[STATE_CAP_STATE]
        )
    );

    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            get_name(),
            STATE_CAP_VOLTAGE_NAME,
            &export_state_buffer_[STATE_CAP_VOLTAGE]
        )
    );

    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            get_name(),
            STATE_INPUT_POWER_NAME,
            &export_state_buffer_[STATE_INPUT_POWER]
        )
    );

    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            get_name(),
            STATE_CAP_POWER_NAME,
            &export_state_buffer_[STATE_CAP_POWER]
        )
    );

    return state_interfaces;

}

std::vector<hardware_interface::CommandInterface> RMSuperCap::export_command_interfaces(){

    std::vector<hardware_interface::CommandInterface> command_interfaces;

    command_interfaces.emplace_back(
        hardware_interface::CommandInterface(
            get_name(),
            COMMAND_FLY_EXTRA_NAME,
            &export_command_buffer_[COMMAND_FLY_EXTRA]
        )
    );

    command_interfaces.emplace_back(
        hardware_interface::CommandInterface(
            get_name(),
            COMMAND_BATTERY_CONSUMPTION_NAME,
            &export_command_buffer_[COMMAND_BATTERY_CONSUMPTION]
        )
    );

    return command_interfaces;

}

DeviceState RMSuperCap::get_device_state() const {
    return DeviceState::ENABLED;
}

CallbackReturn RMSuperCap::enable(){
    return CallbackReturn::SUCCESS;
}

CallbackReturn RMSuperCap::disable(){
    return CallbackReturn::SUCCESS;
}

CallbackReturn RMSuperCap::zero(){
    return CallbackReturn::SUCCESS;
}

std::vector<can_frame> RMSuperCap::get_disable_frames() {
    return {};
}

CallbackReturn RMSuperCap::get_target_receive_headers(std::vector<uint16_t>& headers) {
    headers.clear();
    headers.push_back(can_id);
    return CallbackReturn::SUCCESS;
}

CallbackReturn RMSuperCap::on_init( const hardware_interface::ComponentInfo& info) {

    // 检查can_id参数
    if (info.parameters.find("can_id") != info.parameters.end()) {
        try{
            can_id = static_cast<uint16_t>(std::stoul(info.parameters.at("can_id"), nullptr, 0));
        } catch (const std::exception& e){
            RCLCPP_ERROR(*get_logger(), "Invalid 'can_id' parameter in component '%s': %s", get_name().c_str(), e.what());
            return CallbackReturn::ERROR;
        }
    } else {
        RCLCPP_ERROR(*get_logger(), "Parameter 'can_id' not found in component '%s'", get_name().c_str());
        return CallbackReturn::ERROR;
    }

    // send_can_id
    if (info.parameters.find("send_can_id") != info.parameters.end()) {
        try{
            send_can_id = static_cast<uint16_t>(std::stoul(info.parameters.at("send_can_id"), nullptr, 0));
        } catch (const std::exception& e){
            RCLCPP_ERROR(*get_logger(), "Invalid 'send_can_id' parameter in component '%s': %s", get_name().c_str(), e.what());
            return CallbackReturn::ERROR;
        }
    } else {
        RCLCPP_ERROR(*get_logger(), "Parameter 'send_can_id' not found in component '%s'", get_name().c_str());
        return CallbackReturn::ERROR;
    }

    // power_limit
    if (info.parameters.find("power_limit") != info.parameters.end()) {
        try{
            power_limit_ = std::stod(info.parameters.at("power_limit"));
        } catch (const std::exception& e){
            RCLCPP_ERROR(*get_logger(), "Invalid 'power_limit' parameter in component '%s': %s", get_name().c_str(), e.what());
            return CallbackReturn::ERROR;
        }
    }

    // debug
    debug_ = false;
    if (info.parameters.find("debug") != info.parameters.end()) {
        try{
            debug_ = hardware_interface::parse_bool(info.parameters.at("debug"));
        } catch (const std::exception& e){
            RCLCPP_ERROR(*get_logger(), "Invalid 'debug' parameter in component '%s': %s", get_name().c_str(), e.what());
            return CallbackReturn::ERROR;
        }
    }
    RCLCPP_INFO(*get_logger(), "RMSuperCap '%s' initialized with can_id: 0x%X, send_can_id: 0x%X, debug: %s",
        get_name().c_str(), can_id, send_can_id, debug_ ? "true" : "false");

    if(debug_){
        auto node_ptr = get_node().lock();
        if(!node_ptr){
            RCLCPP_ERROR_STREAM(*get_logger(), "Failed to lock node weak_ptr during initialization of device '" 
                      << get_name() << "'");
            return CallbackReturn::ERROR;
        }

        state_cap_state_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + "/state/cap_state", 10));
        state_cap_voltage_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + "/state/cap_voltage", 10));
        state_input_power_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + "/state/input_power", 10));
        state_cap_power_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + "/state/cap_power", 10));

        command_fly_extra_pub_ =  std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + "/command/fly_extra", 10));
        command_battery_consumption_pub_ =  std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + "/command/battery_consumption", 10));

        read_loop_time_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + "/read_loop_time_ms", 10));
        write_loop_time_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + "/write_loop_time_ms", 10));
    }


    return CallbackReturn::SUCCESS;
        
}

CallbackReturn RMSuperCap::on_configure(std::vector<can_frame>&){
    return CallbackReturn::SUCCESS;
}

CallbackReturn RMSuperCap::on_activate(std::vector<can_frame>& activate_frames){

    can_frame activate_frame;
    activate_frame.can_id = send_can_id;
    activate_frame.can_dlc = sizeof(SuperCapSetStruct);
    SuperCapSetStruct set_data = {};
    set_data.cap_state_set = 1; // 使能超级电容
    memcpy(activate_frame.data, &set_data, sizeof(SuperCapSetStruct));
    activate_frames.push_back(activate_frame);

    return CallbackReturn::SUCCESS;
}

CallbackReturn RMSuperCap::on_deactivate(std::vector<can_frame>&){
    return CallbackReturn::SUCCESS;
}

CallbackReturn RMSuperCap::on_cleanup(std::vector<can_frame>&){
    return CallbackReturn::SUCCESS;
}

CallbackReturn RMSuperCap::on_shutdown(std::vector<can_frame>&){
    return CallbackReturn::SUCCESS;
}



} // namespace RM_hardware_interface
