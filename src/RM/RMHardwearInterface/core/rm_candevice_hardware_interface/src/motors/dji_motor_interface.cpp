#include "rm_candevice_hardware_interface/dji_motor_interface.hpp"

namespace RM_hardware_interface{

inline int16_t combine_bytes_to_int16(uint8_t high_byte, uint8_t low_byte) {
    return static_cast<int16_t>((static_cast<uint16_t>(high_byte) << 8) | static_cast<uint16_t>(low_byte));
}

CallbackReturn DJIMotor::on_init( const hardware_interface::ComponentInfo& info){
    
    params_ = info.parameters;

    // 检查 motor_type
    auto it = params_.find("motor_type");
    if(it == params_.end()){
        RCLCPP_ERROR(*get_logger(), "DJI motor has no motor_type param");
        return CallbackReturn::ERROR;
    }else{
        dji_motor_type_ = string_to_dji_motor_type_(it->second);
    }
    RCLCPP_INFO(*get_logger(), "DJI motor motor_type: %s", it->second.c_str());

    if(dji_motor_type_ == DJI_MOTOR_TYPE::OTHER){
        RCLCPP_ERROR(*get_logger(), "DJI motor has unknown motor_type param: %s", it->second.c_str());
        return CallbackReturn::ERROR;
    }

    // 读取其他参数
    reverse_effort_ = false;
    if(params_.find("reverse_effort") != params_.end()){
        if(params_.at("reverse_effort") == "true" || params_.at("reverse_effort") == "True" || params_.at("reverse_effort") == "1"){
            reverse_effort_ = true;
        }
    }
    RCLCPP_INFO(*get_logger(), "DJI motor reverse_effort: %s", reverse_effort_ ? "true" : "false");


    // reverse_
    if(params_.find("reverse") != params_.end()){
        std::string reverse_str = params_.at("reverse");
        if(reverse_str == "true" || reverse_str == "1"){
            reverse_ = true;
        }else{
            reverse_ = false;
        }
    }else{
        reverse_ = false;
    }
    RCLCPP_INFO(
        *get_logger(),
        "DJIMotor %s reverse: %s",
        info.name.c_str(),
        reverse_ ? "true" : "false"
    );

    // 读取电机can id
    if(params_.find("can_id") == params_.end()){
        RCLCPP_ERROR(*get_logger(), "DJI motor has no can_id param");
        return CallbackReturn::ERROR;
    }else{
        try{
            can_id_ = std::stoi(params_.at("can_id"), nullptr, 0);
            // 检查 can_id 是否合理
            if(can_id_ < 1 || can_id_ > 8){
                RCLCPP_ERROR(*get_logger(), "DJI motor has invalid can_id param: %s", params_.at("can_id").c_str());
                return CallbackReturn::ERROR;
            }
        }catch(std::exception & e){
            RCLCPP_ERROR(*get_logger(), "DJI motor has invalid can_id param: %s", params_.at("can_id").c_str());
            return CallbackReturn::ERROR;
        }
    }
    RCLCPP_INFO(*get_logger(), "DJI motor can_id: %d", can_id_);
    // 读取 reduction_ratio
    bool gear_ratio_found = false;
    if(params_.find("reduction_ratio") != params_.end()){
        try{
            gear_ratio_ = std::stod(params_.at("reduction_ratio"));

            // 检查 gear_ratio 是否合理
            if(gear_ratio_ <= 0.0){
                RCLCPP_ERROR(*get_logger(), "DJI motor has invalid reduction_ratio param: %s", params_.at("reduction_ratio").c_str());
                gear_ratio_ = 1.0;
            }else{
                gear_ratio_found = true;
            }

        }catch(std::exception & e){
            RCLCPP_ERROR(*get_logger(), "DJI motor has invalid reduction_ratio param: %s", params_.at("reduction_ratio").c_str());
        }
    }

    if(!gear_ratio_found){
        switch(dji_motor_type_){
            case DJI_MOTOR_TYPE::GM6020:
                gear_ratio_ = 1.0;
                break;
            case DJI_MOTOR_TYPE::C610:
                gear_ratio_ = 36.0;
                break;
            case DJI_MOTOR_TYPE::C620:
                gear_ratio_ = 3591.0/187.0;
                break;
            default:
                gear_ratio_ = 1.0;
                break;
        }
        RCLCPP_WARN(*get_logger(), "DJI motor has no reduction_ratio param, use default: %f", gear_ratio_);
    }
    RCLCPP_INFO(*get_logger(), "DJI motor reduction_ratio: %f", gear_ratio_);

    // offset
    position_offset_ = 0.0;
    if(params_.find("offset") != params_.end()){
        try{
            position_offset_ = std::stod(params_.at("offset"));
        }catch(std::exception & e){
            RCLCPP_ERROR(*get_logger(), "DJI motor has invalid offset param: %s", params_.at("offset").c_str());
        }
    }
    RCLCPP_INFO(*get_logger(), "DJI motor offset: %f", position_offset_);

    // init_pos
    double initial_position = 0.0;
    if(params_.find("init_pos") != params_.end()){
        try{
            initial_position = std::stod(params_.at("init_pos"));
        }catch(std::exception & e){
            RCLCPP_ERROR(*get_logger(), "DJI motor has invalid init_pos param: %s", params_.at("init_pos").c_str());
        }
    }
    RCLCPP_INFO(*get_logger(), "DJI motor init_pos: %f", initial_position);

    // velocity low-pass (discrete, fixed alpha)
    if(params_.find("velocity_lpf_alpha") != params_.end()){
        try{
            vel_lpf_alpha_ = std::stod(params_.at("velocity_lpf_alpha"));
        }catch(const std::exception & e){
            RCLCPP_WARN(*get_logger(), "DJI motor invalid velocity_lpf_alpha: %s, disable filtering", e.what());
            vel_lpf_alpha_ = 0.0;
        }
        if(vel_lpf_alpha_ <= 0.0 || vel_lpf_alpha_ > 1.0){
            RCLCPP_WARN(*get_logger(), "DJI motor velocity_lpf_alpha out of range (0,1], disable filtering");
            vel_lpf_alpha_ = 0.0;
        }
    }else if(params_.find("velocity_lpf_cutoff_hz") != params_.end()){
        try{
            double fc = std::stod(params_.at("velocity_lpf_cutoff_hz"));
            double fs = 0.0;
            if(params_.find("velocity_lpf_sample_hz") != params_.end()){
                fs = std::stod(params_.at("velocity_lpf_sample_hz"));
            }
            if(fc > 0.0 && fs > 0.0){
                vel_lpf_alpha_ = 1.0 - std::exp(-2.0 * M_PI * fc / fs);
                vel_lpf_alpha_ = std::clamp(vel_lpf_alpha_, 0.0, 1.0);
            }else{
                RCLCPP_WARN(*get_logger(), "DJI motor cutoff/sample invalid (fc=%f, fs=%f), disable filtering", fc, fs);
                vel_lpf_alpha_ = 0.0;
            }
        }catch(const std::exception & e){
            RCLCPP_WARN(*get_logger(), "DJI motor invalid velocity_lpf_* params: %s, disable filtering", e.what());
            vel_lpf_alpha_ = 0.0;
        }
    }
    RCLCPP_INFO(*get_logger(), "DJI motor velocity_lpf_alpha: %f", vel_lpf_alpha_);

    // 读取转矩常数 torque_constant
    bool torque_constant_found = false;
    if(params_.find("torque_constant") != params_.end()){
        try{
            torque_constant_ = std::stod(params_.at("torque_constant"));
            torque_constant_found = true;
        }catch(std::exception & e){
            RCLCPP_ERROR(*get_logger(), "DJI motor has invalid torque_constant param: %s", params_.at("torque_constant").c_str());
        }
    }

    // 读取 current_control
    if(params_.find("current_control") != params_.end()){
        if(params_.at("current_control") == "true" || params_.at("current_control") == "True" || params_.at("current_control") == "1"){
            current_control_ = true;
        }
    }
    RCLCPP_INFO(*get_logger(), "DJI motor current_control: %s", current_control_ ? "true" : "false");

    // 读取 send_peer_times_
    if(params_.find("send_peer_times") != params_.end()){
        try{
            send_peer_times_ = std::stoi(params_.at("send_peer_times"));
            if(send_peer_times_ < 1){
                RCLCPP_WARN(*get_logger(), "DJI motor has invalid send_peer_times param: %s, use 1", params_.at("send_peer_times").c_str());
                send_peer_times_ = 1;
            }
        }catch(std::exception & e){
            RCLCPP_WARN(*get_logger(), "DJI motor has invalid send_peer_times param: %s, use 1", params_.at("send_peer_times").c_str());
            send_peer_times_ = 1;
        }
    }
    RCLCPP_INFO(*get_logger(), "DJI motor send_peer_times: %d", send_peer_times_);

    // 读取 no_skip_
    if(params_.find("no_skip") != params_.end()){
        if(params_.at("no_skip") == "true" || params_.at("no_skip") == "True" || params_.at("no_skip") == "1"){
            no_skip_ = true;
        }
    }
    RCLCPP_INFO(*get_logger(), "DJI motor no_skip: %s", no_skip_ ? "true" : "false");

    if(!torque_constant_found){
        switch(dji_motor_type_){
            case DJI_MOTOR_TYPE::GM6020:
                torque_constant_ = 0.741; // Nm/A
                break;
            case DJI_MOTOR_TYPE::C610:
                torque_constant_ = 0.18; // Nm/A
                break;
            case DJI_MOTOR_TYPE::C620:
                torque_constant_ = 0.3; // Nm/A
                break;
            default:
                torque_constant_ = 0.1;
                break;
        }
        RCLCPP_WARN(*get_logger(), "DJI motor has no torque_constant param, use default: %f", torque_constant_);
    }

    // 按照 dji_motor_type_ 填充电机对应参数
    switch(dji_motor_type_){
        case DJI_MOTOR_TYPE::GM6020:
            current_max_ = 3;
            current_encoder_max_ = 16384;
            position_max_ = 2.0 * M_PI;
            position_min_ = 0.0;
            position_encoder_max_ = 8191;
            have_temperature_ = true;
            break;
        case DJI_MOTOR_TYPE::C610:
            current_max_ = 10;
            current_encoder_max_ = 10000;
            position_max_ = 2.0 * M_PI;
            position_min_ = 0.0;
            position_encoder_max_ = 8191;
            have_temperature_ = false;
            break;
        case DJI_MOTOR_TYPE::C620:
            current_max_ = 20;
            current_encoder_max_ = 16384;
            position_max_ = 2.0 * M_PI;
            position_min_ = 0.0;
            position_encoder_max_ = 8191;
            have_temperature_ = true;
            break;
        default:
            RCLCPP_ERROR(*get_logger(), "DJI motor has unknown motor_type param");
            return CallbackReturn::ERROR;
            break;
    }
    RCLCPP_INFO(*get_logger(), "DJI motor current_max: %f", current_max_);
    RCLCPP_INFO(*get_logger(), "DJI motor current_encoder_max: %u", current_encoder_max_);
    RCLCPP_INFO(*get_logger(), "DJI motor position_max: %f", position_max_);
    RCLCPP_INFO(*get_logger(), "DJI motor position_min: %f", position_min_);
    RCLCPP_INFO(*get_logger(), "DJI motor position_encoder_max: %u", position_encoder_max_);
    RCLCPP_INFO(*get_logger(), "DJI motor have_temperature: %s", have_temperature_ ? "true" : "false");
    // 配置CAN通信相关的参数
    switch (dji_motor_type_){
    case DJI_MOTOR_TYPE::GM6020:
        feedback_id_ = 0x204 + can_id_;
        if(can_id_ > 4){
            command_id_ = 0X2FE;
            command_frame_pose_ = (can_id_ - 5)*2;
        }else{
            command_id_ = 0X1FE;
            command_frame_pose_ = (can_id_ - 1)*2;
        }
        break;
    case DJI_MOTOR_TYPE::C610:
        feedback_id_ = 0x200 + can_id_;
        if(can_id_ > 4){
            command_id_ = 0X1FF;
            command_frame_pose_ = (can_id_ - 5)*2;
        }else{
            command_id_ = 0X200;
            command_frame_pose_ = (can_id_ - 1)*2;
        }
        break;
    case DJI_MOTOR_TYPE::C620:
        feedback_id_ = 0x200 + can_id_;
        if(can_id_ > 4){
            command_id_ = 0X1FF;
            command_frame_pose_ = (can_id_ - 5)*2;
        }else{
            command_id_ = 0X200;
            command_frame_pose_ = (can_id_ - 1)*2;
        }
        break;
    default:
        RCLCPP_ERROR(*get_logger(), "DJI motor has unknown motor_type param");
        return CallbackReturn::ERROR;
        break;
    }
    RCLCPP_INFO(*get_logger(), "DJI motor feedback_id: 0x%X", feedback_id_);
    RCLCPP_INFO(*get_logger(), "DJI motor command_id: 0x%X", command_id_);
    RCLCPP_INFO(*get_logger(), "DJI motor command_frame_pose: %d", command_frame_pose_);

    // 读取 max_motor_temperature_
    if(params_.find("max_motor_temperature") != params_.end()){
        try{
            max_motor_temperature_ = std::stod(params_.at("max_motor_temperature"));
        }catch(std::exception & e){
            RCLCPP_ERROR(*get_logger(), "DJI motor has invalid max_motor_temperature param: %s", params_.at("max_motor_temperature").c_str());
        }
    }
    RCLCPP_INFO(*get_logger(), "DJI motor max_motor_temperature: %f", max_motor_temperature_);
    // 检查电机是否支持温度反馈
    if(!have_temperature_){
        RCLCPP_WARN(*get_logger(), "DJI motor does not support temperature feedback, over temperature protection disabled");
        max_motor_temperature_ = std::numeric_limits<double>::max();
    }

    // 初始化转圈计数器
    turn_counter_ = std::make_shared<RM_TurnCounter::TurnCounter>(
        position_max_ + (reverse_ ? -position_offset_ : position_offset_), 
        position_min_ + (reverse_ ? -position_offset_ : position_offset_), 
        gear_ratio_,
        (dji_motor_type_ == DJI_MOTOR_TYPE::GM6020 ? true : false),
        (reverse_ ? -initial_position : initial_position),
        no_skip_
    );

    command_interfaces_.clear();
    state_interfaces_.clear();

    command_interfaces_.assign(1, 0.0);
    state_interfaces_.assign(have_temperature_ ? 5 : 4, 0.0);

    init_debug_publishers_();

    return CallbackReturn::SUCCESS;
}

CanProcessResult DJIMotor::read(const struct can_frame& frame){
    if(!turn_counter_ || state_interfaces_.size() < 4 || (have_temperature_ && state_interfaces_.size() < 5)){
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DJI motor %s interface buffers are not initialized correctly", get_name().c_str()
        );
        return CanProcessResult::ERROR;
    }

    if(frame.can_id != feedback_id_){
        return CanProcessResult::NOT_FOR_ME;
    }

    double position = 0.0;
    double velocity = 0.0;
    double torque = 0.0;
    double current = 0.0;

    try{
        if(turn_counter_reset_requested_.exchange(false)){
            turn_counter_->reset();
        }
        position = turn_counter_->update(combine_bytes_to_int16(frame.data[0], frame.data[1]) / double(position_encoder_max_) * 2.0 * M_PI);
        velocity = combine_bytes_to_int16(frame.data[2], frame.data[3]) * 2.0 * M_PI / (60.0) / gear_ratio_;
        current = combine_bytes_to_int16(frame.data[4], frame.data[5]) / double(current_encoder_max_) * current_max_;

        torque = torque_constant_ * current;
    }
    catch(std::exception & e){
        RCLCPP_ERROR(*get_logger(), "DJI motor failed to process CAN frame: %s", e.what());
        return CanProcessResult::ERROR;
    }

    // 反转
    if(reverse_){
        position = -position;
        velocity = -velocity;
        torque = -torque;
        current = -current;
    }
    // 力矩反转
    if(reverse_effort_){
        torque = -torque;
        current = -current;
    }

    // 一阶低通滤波速度反馈（可选）
    double velocity_filtered = velocity;
    if(vel_lpf_alpha_ > 0.0){
        if(!vel_lpf_inited_){
            vel_lpf_state_ = velocity;
            vel_lpf_inited_ = true;
        }else{
            vel_lpf_state_ += vel_lpf_alpha_ * (velocity - vel_lpf_state_);
        }
        velocity_filtered = vel_lpf_state_;
    }

    // 输入到 state interfaces
    state_interfaces_[STATE_POSITION_INDEX] = position;
    state_interfaces_[STATE_VELOCITY_INDEX] = velocity_filtered;
    state_interfaces_[STATE_EFFORT_INDEX] = torque;
    state_interfaces_[STATE_CURRENT_INDEX] = current;

    // 温度
    if(have_temperature_){
        state_interfaces_[STATE_TEMPERATURE_INDEX] = double(frame.data[6]);
        // 检查是否过温
        if(state_interfaces_[STATE_TEMPERATURE_INDEX] > max_motor_temperature_){
            over_temperature_ = true;
            RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 5000, "DJI motor " << get_name() << " over temperature: " << state_interfaces_[STATE_TEMPERATURE_INDEX] << "C");
        }else{
            over_temperature_ = false;
        }
    }

    publish_debug_states_();

    return CanProcessResult::SUCCESS;
}

hardware_interface::return_type DJIMotor::write(std::unordered_map<uint32_t, struct can_frame>& frames){

    // 控频
    send_count_ ++;
    if(send_count_ % send_peer_times_ != 0){
        return hardware_interface::return_type::OK;
    }
    send_count_ = 0;

    publish_debug_refs_();

    if(command_interfaces_.size() < 1){
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DJI motor %s command interfaces are not initialized correctly", get_name().c_str()
        );
        return hardware_interface::return_type::ERROR;
    }

    if(frames.find(command_id_) == frames.end()){
        struct can_frame frame = {};
        frame.can_id = command_id_;
        frame.can_dlc = 8;
        for(int i=0; i<8; i++){
            frame.data[i] = 0;
        }
        frames.insert_or_assign(command_id_, frame);
    }

    // 检查是否过温
    if(over_temperature_){
        RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 5000, "DJI motor " << get_name() << " is over temperature, sending zero effort frame");
        return hardware_interface::return_type::OK;
    }

    struct can_frame & frame = frames[command_id_];

    if(!external_enable_.load()){
        frame.data[command_frame_pose_] = 0;
        frame.data[command_frame_pose_ + 1] = 0;
        enabled_.store(false);
    }
    else{
        double command = 0;
        if(current_control_){
            command = command_interfaces_[COMMAND_EFFORT_OR_CURRENT_INDEX]; // 直接使用电流指令 A
        }
        else{
            command = command_interfaces_[COMMAND_EFFORT_OR_CURRENT_INDEX] / torque_constant_; // 计算电流指令 A
        }
        if(reverse_effort_) command = -command;
        if(reverse_) command = -command;

        // 限幅
        command = std::clamp(command, -current_max_, current_max_);

        int16_t current = static_cast<int16_t>(command / current_max_ * current_encoder_max_);

        frame.data[command_frame_pose_] = (current >> 8) & 0xFF;
        frame.data[command_frame_pose_ + 1] = current & 0xFF;
        enabled_.store(true);
    }

    return hardware_interface::return_type::OK;

}

std::vector<can_frame> DJIMotor::get_disable_frames(){
    struct can_frame frame = {};
    frame.can_id = command_id_;
    frame.can_dlc = 8;
    for(int i=0; i<8; i++){
        frame.data[i] = 0;
    }
    return {frame};
}

CallbackReturn DJIMotor::get_target_receive_headers(std::vector<uint16_t>& headers){
    headers.clear();
    headers.push_back(static_cast<uint16_t>(feedback_id_));
    return CallbackReturn::SUCCESS;
}

DeviceState DJIMotor::get_device_state() const{
    if(enabled_.load()){
        return DeviceState::ENABLED;
    }else{
        return DeviceState::DISABLED;
    }
}

CallbackReturn DJIMotor::enable(){
    external_enable_.store(true);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DJIMotor::disable(){
    external_enable_.store(false);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DJIMotor::zero(){
    zero_flag_.store(true);
    turn_counter_reset_requested_.store(true);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DJIMotor::on_configure(std::vector<can_frame>& ){
    return CallbackReturn::SUCCESS;
}
CallbackReturn DJIMotor::on_activate(std::vector<can_frame>& ){
    return CallbackReturn::SUCCESS;
}

CallbackReturn DJIMotor::on_deactivate(std::vector<can_frame>& frames){
    frames.push_back(get_disable_frames()[0]);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DJIMotor::on_cleanup(std::vector<can_frame>& frames){
    frames.push_back(get_disable_frames()[0]);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DJIMotor::on_shutdown(std::vector<can_frame>& frames){
    frames.push_back(get_disable_frames()[0]);
    return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DJIMotor::export_state_interfaces(){
    std::vector<hardware_interface::StateInterface> state_interfaces;
    if(state_interfaces_.size() < 4 || (have_temperature_ && state_interfaces_.size() < 5)){
        RCLCPP_ERROR(
            *get_logger(),
            "DJI motor %s state interface buffer is invalid: %zu",
            get_name().c_str(),
            state_interfaces_.size()
        );
        return state_interfaces;
    }
    state_interfaces.reserve(have_temperature_ ? 5 : 4);
    state_interfaces.push_back(hardware_interface::StateInterface(get_name(), "position", &state_interfaces_[STATE_POSITION_INDEX]));
    state_interfaces.push_back(hardware_interface::StateInterface(get_name(), "velocity", &state_interfaces_[STATE_VELOCITY_INDEX]));
    state_interfaces.push_back(hardware_interface::StateInterface(get_name(), "effort", &state_interfaces_[STATE_EFFORT_INDEX]));
    state_interfaces.push_back(hardware_interface::StateInterface(get_name(), "current", &state_interfaces_[STATE_CURRENT_INDEX]));
    if(have_temperature_){
        state_interfaces.push_back(hardware_interface::StateInterface(get_name(), "temperature", &state_interfaces_[STATE_TEMPERATURE_INDEX]));
    }
    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DJIMotor::export_command_interfaces(){
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    if(command_interfaces_.size() < 1){
        RCLCPP_ERROR(
            *get_logger(),
            "DJI motor %s command interface buffer is invalid: %zu",
            get_name().c_str(),
            command_interfaces_.size()
        );
        return command_interfaces;
    }
    command_interfaces.reserve(1);
    if(current_control_){
        command_interfaces.push_back(hardware_interface::CommandInterface(get_name(), "current", &command_interfaces_[COMMAND_EFFORT_OR_CURRENT_INDEX]));
    }
    else{
        command_interfaces.push_back(hardware_interface::CommandInterface(get_name(), "effort", &command_interfaces_[COMMAND_EFFORT_OR_CURRENT_INDEX]));
    }
    return command_interfaces;
}

} // namespace RM_hardware_interface
