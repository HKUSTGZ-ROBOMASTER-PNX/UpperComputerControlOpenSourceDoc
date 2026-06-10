#include "rm_candevice_hardware_interface/dm_motor_interface.hpp"

namespace RM_hardware_interface{

inline int16_t combine_bytes_to_int16(uint8_t high_byte, uint8_t low_byte) {
    return static_cast<int16_t>((static_cast<uint16_t>(high_byte) << 8) | static_cast<uint16_t>(low_byte));
}


inline int float_to_uint(float x_float, float x_min, float x_max, int bits){
    /* Converts a float to an unsigned int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}


inline float uint_to_float(int x_int, float x_min, float x_max, int bits){
    /* converts unsigned int to float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

inline float loop_float_constrain(float input, float minValue, float maxValue){
    if (maxValue < minValue)
        return input; // 保持原样，因为输入的范围不合逻辑

    const float range = maxValue - minValue;

    if (range == 0.0f)
        return minValue; // 最大值和最小值相等时直接返回任一值

    float normalizedInput = input - minValue;

    normalizedInput = normalizedInput-range*int(normalizedInput/range);

    if (normalizedInput < 0)
        normalizedInput += range; // 确保结果非负

    return minValue + normalizedInput;
}

CallbackReturn DMMotor::on_init( const hardware_interface::ComponentInfo& info){
    
    params_ = info.parameters;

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
        "DMMotor %s reverse: %s",
        info.name.c_str(),
        reverse_ ? "true" : "false"
    );
    // canid
    if(params_.find("can_id") == params_.end()){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " missing param canid");
        return CallbackReturn::ERROR;
    }

    try{
        can_id_ = std::stoi(params_.at("can_id"), nullptr, 0);
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid canid: " << e.what());
        return CallbackReturn::ERROR;
    }

    if(can_id_ > 15){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " canid out of range [0, 15], [0x00, 0x0F]: 0x" << std::hex << int(can_id_) << std::dec);
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " canid: 0x" << std::hex << int(can_id_) << std::dec);

    // control model
    if(params_.find("control_model") == params_.end()){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " missing param control_model");
        return CallbackReturn::ERROR;
    } 
    control_model_ = str_to_control_model_(params_.at("control_model"));
    if(control_model_ == ControlModel::ERROR){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid control_model: " << params_.at("control_model"));
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " control_model: " << control_model_to_string_(control_model_));

    // synchronousbelt_efficiency_
    if(params_.find("synchronousbelt_efficiency") != params_.end()){
        try{
            synchronousbelt_efficiency_ = std::stod(params_.at("synchronousbelt_efficiency"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid synchronousbelt_efficiency: " << e.what());
            return CallbackReturn::ERROR;
        }
        if(synchronousbelt_efficiency_ <= 0.0){
            RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " synchronousbelt_efficiency must be positive: " << synchronousbelt_efficiency_);
            return CallbackReturn::ERROR;
        }
    }
    else{
        synchronousbelt_efficiency_ = 1.0;
    }

    // velocity low-pass (discrete, fixed alpha)
    if(params_.find("velocity_lpf_alpha") != params_.end()){
        try{
            vel_lpf_alpha_ = std::stod(params_.at("velocity_lpf_alpha"));
        }
        catch(const std::exception & e){
            RCLCPP_WARN_STREAM(*get_logger(), "DM motor " << get_name() << " invalid velocity_lpf_alpha: " << e.what() << ", disable filtering");
            vel_lpf_alpha_ = 0.0;
        }
        if(vel_lpf_alpha_ <= 0.0 || vel_lpf_alpha_ > 1.0){
            RCLCPP_WARN_STREAM(*get_logger(), "DM motor " << get_name() << " velocity_lpf_alpha out of range (0,1], disable filtering");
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
                RCLCPP_WARN_STREAM(*get_logger(), "DM motor " << get_name() << " cutoff/sample invalid (fc=" << fc << ", fs=" << fs << "), disable filtering");
                vel_lpf_alpha_ = 0.0;
            }
        }
        catch(const std::exception & e){
            RCLCPP_WARN_STREAM(*get_logger(), "DM motor " << get_name() << " invalid velocity_lpf_* params: " << e.what() << ", disable filtering");
            vel_lpf_alpha_ = 0.0;
        }
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " velocity_lpf_alpha: " << vel_lpf_alpha_);

    // master id or MST_ID
    if(params_.find("master_id") == params_.end() && params_.find("MST_ID") == params_.end()){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name()   << " missing param master_id or MST_ID");
        return CallbackReturn::ERROR;
    }
    
    try{
        if(params_.find("master_id") != params_.end()){
            master_id_ = std::stoi(params_.at("master_id"), nullptr, 0);
        }
        else{
            master_id_ = std::stoi(params_.at("MST_ID"), nullptr, 0);
        }
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid master_id/MST_ID: " << e.what());
        return CallbackReturn::ERROR;
    }

    if(master_id_ > 0xFF){
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " master_id out of range [0, 255], [0x00, 0xFF]: 0x" << std::hex << int(master_id_) << std::dec);
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " master_id:  0x" << std::hex << int(master_id_) << std::dec);

    // send_peer_times
    if(params_.find("send_peer_times") != params_.end()){
        try{
            send_peer_times_ = std::stoi(params_.at("send_peer_times"));
            if(send_peer_times_ < 1){
                RCLCPP_WARN_STREAM(*get_logger(), "DM motor " << get_name() << " send_peer_times must be positive, use 1");
                send_peer_times_ = 1;
            }
        }
        catch(const std::exception & e){
            RCLCPP_WARN_STREAM(*get_logger(), "DM motor " << get_name() << " invalid send_peer_times: " << e.what() << ", use 1");
            send_peer_times_ = 1;
        }
    }
    else{
        send_peer_times_ = 1;
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " send_peer_times: " << send_peer_times_);

    // limits_
    // 设置电机的限制参数
    try{
        limits_.MaxPosition = std::stof(params_.at("max_position"));
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " max_position not specified or invalid");
        return CallbackReturn::ERROR;
    }
    try{
        limits_.MinPosition = std::stof(params_.at("min_position"));
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " min_position not specified or invalid");
        return CallbackReturn::ERROR;
    }
    try{
        limits_.MaxVelocity = std::stof(params_.at("max_velocity"));
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " max_velocity not specified or invalid");
        return CallbackReturn::ERROR;
    }
    try{
        limits_.MinVelocity = std::stof(params_.at("min_velocity"));
    }
    catch(const std::exception & e){
        RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " min_velocity not specified or invalid");
        return CallbackReturn::ERROR;
    }
    // 输出这些limit
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " limits: ");
    RCLCPP_INFO_STREAM(*get_logger(), "  MaxPosition: " << limits_.MaxPosition);
    RCLCPP_INFO_STREAM(*get_logger(), "  MinPosition: " << limits_.MinPosition);
    RCLCPP_INFO_STREAM(*get_logger(), "  MaxVelocity: " << limits_.MaxVelocity);
    RCLCPP_INFO_STREAM(*get_logger(), "  MinVelocity: " << limits_.MinVelocity);


    if (control_model_ == ControlModel::MIT){
        try{
            limits_.MaxTorque = std::stof(params_.at("max_torque"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " max_torque not specified or invalid");
            return CallbackReturn::ERROR;
        }
        try{
            limits_.MinTorque = std::stof(params_.at("min_torque"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " min_torque not specified or invalid");
            return CallbackReturn::ERROR;
        }
        try{
            limits_.MaxKp = std::stof(params_.at("max_kp"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " max_kp not specified or invalid");
            return CallbackReturn::ERROR;
        }
        try{
            limits_.MaxKd = std::stof(params_.at("max_kd"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " max_kd not specified or invalid");
            return CallbackReturn::ERROR;
        }

        // 输出这些limit
        RCLCPP_INFO_STREAM(*get_logger(), "  MaxTorque: " << limits_.MaxTorque);
        RCLCPP_INFO_STREAM(*get_logger(), "  MinTorque: " << limits_.MinTorque);
        RCLCPP_INFO_STREAM(*get_logger(), "  MaxKp: " << limits_.MaxKp);
        RCLCPP_INFO_STREAM(*get_logger(), "  MaxKd: " << limits_.MaxKd);
    }
    else if(control_model_ == ControlModel::EFFORT){
        try{
            limits_.MaxTorque = std::stof(params_.at("max_torque"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " max_torque not specified or invalid");
            return CallbackReturn::ERROR;
        }
        try{
            limits_.MinTorque = std::stof(params_.at("min_torque"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "Motor " << get_name() << " min_torque not specified or invalid");
            return CallbackReturn::ERROR;
        }
        // 输出这些limit
        RCLCPP_INFO_STREAM(*get_logger(), "  MaxTorque: " << limits_.MaxTorque);
        RCLCPP_INFO_STREAM(*get_logger(), "  MinTorque: " << limits_.MinTorque);
    }

    // 同步带同步器
    if(params_.find("synchronousbelt_ratio") != params_.end()){

        turncounter_rate_ = std::stof(params_.at("synchronousbelt_ratio"));
        if(turncounter_rate_ < 0.0){
            RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid synchronousbelt_ratio: " << params_.at("synchronousbelt_ratio"));
            return CallbackReturn::ERROR;
        }

        try{
            turncounter_ptr_ = std::make_shared<RM_TurnCounter::TurnCounter>(
                limits_.MaxPosition,
                limits_.MinPosition,
                turncounter_rate_,
                true,
                0.0,
                true
            );
        }
        catch (std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " failed to create turncounter: " << e.what());
            return CallbackReturn::ERROR;
        }

        RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " using synchronousbelt with ratio " << params_.at("synchronousbelt_ratio"));
    }

    // safe temperature thresholds max_motor_temperature_ max_mos_temperature_
    if(params_.find("max_motor_temperature") != params_.end()){
        try{
            max_motor_temperature_ = std::stod(params_.at("max_motor_temperature"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid max_motor_temperature: " << e.what());
            return CallbackReturn::ERROR;
        }
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " max_motor_temperature: " << max_motor_temperature_);
    if(params_.find("max_mos_temperature") != params_.end()){
        try{
            max_mos_temperature_ = std::stod(params_.at("max_mos_temperature"));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid max_mos_temperature: " << e.what());
            return CallbackReturn::ERROR;
        }
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " max_mos_temperature: " << max_mos_temperature_);

    // command_id_
    switch (control_model_){
    case ControlModel::MIT:
        command_id_ = can_id_;
        break;
    case ControlModel::EFFORT:
        command_id_ = can_id_;
        break;
    case ControlModel::POSITION:
        command_id_ = 0x100 + can_id_;
        break;
    case ControlModel::VELOCITY:
        command_id_ = 0x200 + can_id_;
        break;
    default:
        RCLCPP_ERROR_STREAM(*get_logger(), "DM motor " << get_name() << " invalid control_model");
        return CallbackReturn::ERROR;
        break;
    }
    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " command_id: 0x" << std::hex << command_id_ << std::dec);

    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " limits:");
    RCLCPP_INFO_STREAM(*get_logger(), "  MaxPosition: " << limits_.MaxPosition);
    RCLCPP_INFO_STREAM(*get_logger(), "  MinPosition: " << limits_.MinPosition);
    RCLCPP_INFO_STREAM(*get_logger(), "  MaxVelocity: " << limits_.MaxVelocity);
    RCLCPP_INFO_STREAM(*get_logger(), "  MinVelocity: " << limits_.MinVelocity);
    if(control_model_ == ControlModel::MIT){
        RCLCPP_INFO_STREAM(*get_logger(), "  MaxTorque: " << limits_.MaxTorque);
        RCLCPP_INFO_STREAM(*get_logger(), "  MinTorque: " << limits_.MinTorque);
        RCLCPP_INFO_STREAM(*get_logger(), "  MaxKp: " << limits_.MaxKp);
        RCLCPP_INFO_STREAM(*get_logger(), "  MaxKd: " << limits_.MaxKd);
    }
    else if(control_model_ == ControlModel::EFFORT){
        RCLCPP_INFO_STREAM(*get_logger(), "  MaxTorque: " << limits_.MaxTorque);
        RCLCPP_INFO_STREAM(*get_logger(), "  MinTorque: " << limits_.MinTorque);
    }


    // 初始化 四个特殊帧
    enable_frame_.can_id = command_id_;
    enable_frame_.can_dlc = 8;
    std::copy(std::begin(Enable_Frame), std::end(Enable_Frame), std::begin(enable_frame_.data));
    disable_frame_.can_id = command_id_;
    disable_frame_.can_dlc = 8;
    std::copy(std::begin(Disable_Frame), std::end(Disable_Frame), std::begin(disable_frame_.data));
    save_zero_position_frame_.can_id = command_id_;
    save_zero_position_frame_.can_dlc = 8;
    std::copy(std::begin(SaveZeroPosition_Frame), std::end(SaveZeroPosition_Frame), std::begin(save_zero_position_frame_.data));
    clear_error_frame_.can_id = command_id_;
    clear_error_frame_.can_dlc = 8;
    std::copy(std::begin(ClearError_Frame), std::end(ClearError_Frame), std::begin(clear_error_frame_.data));

    // Allocate interfaces once in init to keep exported pointers stable.
    state_interfaces_.clear();
    state_interfaces_.assign(expected_state_interface_count_(), 0.0);

    command_interfaces_.clear();
    command_interfaces_.assign(expected_command_interface_count_(), 0.0);

    init_debug_publishers_();

    RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " initialization complete");

    return CallbackReturn::SUCCESS;
}


CanProcessResult DMMotor::read(const struct can_frame& frame){
    if(state_interfaces_.size() < expected_state_interface_count_()){
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM motor %s state interfaces are not initialized correctly", get_name().c_str()
        );
        return CanProcessResult::ERROR;
    }

    if(frame.can_id != master_id_){
        return CanProcessResult::NOT_FOR_ME;
    }
    if(frame.can_dlc != 8){
        return CanProcessResult::NOT_FOR_ME;
    }
    MotorFeedBackTypeDef feedback = {};

    feedback.ID = frame.data[0] & 0x0F;

    if(feedback.ID != can_id_){
        return CanProcessResult::NOT_FOR_ME;
    }

    feedback.ERR = static_cast<CANFrameProcessorError>(frame.data[0] >> 4);
    feedback.PositionFdb = (frame.data[1] << 8) | frame.data[2];
    feedback.SpeedFdb = (frame.data[3] << 4) | (frame.data[4] >> 4);
    feedback.TorqueFdb = ((frame.data[4] & 0x0F) << 8) | frame.data[5];
    feedback.TemMOS = frame.data[6];
    feedback.TemRotor = frame.data[7];

    // double position = loop_float_constrain(uint_to_float(feedback.PositionFdb, limits_.MinPosition, limits_.MaxPosition, 16), -M_PI, M_PI);
    double position = uint_to_float(feedback.PositionFdb, limits_.MinPosition, limits_.MaxPosition, 16);
    double velocity = uint_to_float(feedback.SpeedFdb, limits_.MinVelocity, limits_.MaxVelocity, 12);
    double torque = uint_to_float(feedback.TorqueFdb, limits_.MinTorque, limits_.MaxTorque, 12);
    double tem_mos = static_cast<double>(feedback.TemMOS);
    double tem_rotor = static_cast<double>(feedback.TemRotor);

    //同步带处理
    if(turncounter_ptr_ != nullptr){
        position = turncounter_ptr_->update(position);
        velocity = velocity / turncounter_rate_;
        torque = torque * turncounter_rate_;
    }

    CANFrameProcessorError err = feedback.ERR;

    // 温度过高保护
    if(tem_mos >= max_mos_temperature_){
        RCLCPP_ERROR(*get_logger(), "DM motor %s MOS temperature too high: %.1f >= %.1f, disabling motor", get_name().c_str(), tem_mos, max_mos_temperature_);
        over_temperature_ = true;
    }
    else if(tem_rotor >= max_motor_temperature_){
        RCLCPP_ERROR(*get_logger(), "DM motor %s motor temperature too high: %.1f >= %.1f, disabling motor", get_name().c_str(), tem_rotor, max_motor_temperature_);
        over_temperature_ = true;
    }
    else{
        over_temperature_ = false;
    }

    double error_label = static_cast<double>(err);
    if (reverse_){
        position = -position;
        velocity = -velocity;
        torque = -torque;
    }

    // one-pole low-pass on velocity feedback (optional)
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

    torque *= synchronousbelt_efficiency_;

    state_interfaces_[STATE_POSITION_INDEX] = position;
    state_interfaces_[STATE_VELOCITY_INDEX] = velocity_filtered;
    state_interfaces_[STATE_EFFORT_INDEX] = torque;
    state_interfaces_[STATE_TEMPERATURE_INDEX] = tem_mos;
    state_interfaces_[STATE_TEMPERATURE_ROTOR_INDEX] = tem_rotor;
    state_interfaces_[STATE_ERROR_INDEX] = error_label;


    if(err == CANFrameProcessorError::OK_ENABLE){
        enabled_.store(true);
        error_occurred_ = false;
    } else {
        
        if(err != CANFrameProcessorError::ERR_DISABLE){
            error_occurred_ = true;
            RCLCPP_WARN(*get_logger(), "DM motor %s error occurred, error code: %d, error name: %s", get_name().c_str(), static_cast<int>(err), can_frame_processor_error_to_string_(err).c_str());
        }
        else{
            enabled_.store(false);
            error_occurred_ = false;
        }
    }

    publish_debug_states_();

    return CanProcessResult::SUCCESS;
}

hardware_interface::return_type DMMotor::write(std::unordered_map<uint32_t, struct can_frame>& frames){

    // 控频
    send_count_ ++;
    if(send_count_ % send_peer_times_ != 0){
        return hardware_interface::return_type::OK;
    }
    send_count_ = 0;

    publish_debug_refs_();

    if(command_interfaces_.size() < expected_command_interface_count_()){
        RCLCPP_ERROR_THROTTLE(
            *get_logger(), *get_clock(), 5000,
            "DM motor %s command interfaces are not initialized correctly", get_name().c_str()
        );
        return hardware_interface::return_type::ERROR;
    }

    // 检查是否过温
    if(over_temperature_){
        // 发送失能帧
        frames.insert_or_assign(disable_frame_.can_id, disable_frame_);
        RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 5000, "DM motor " << get_name() << " is over temperature, sending disable frame");
        return hardware_interface::return_type::OK;
    }

    // 处理命令
    if(control_model_ == ControlModel::ERROR){
        RCLCPP_ERROR_STREAM_THROTTLE(*get_logger(), *get_clock(), 5000, "DM motor " << get_name() << " has invalid control_model, cannot write command");
        return hardware_interface::return_type::OK;
    }
    else if(control_model_ == ControlModel::VELOCITY){
        float velocity_des = static_cast<float>(command_interfaces_[COMMAND_V_VELOCITY_INDEX]);

        if(turncounter_ptr_ != nullptr){
            velocity_des = velocity_des * turncounter_rate_;
        }

        if(reverse_){
            velocity_des = -velocity_des;
        }
        can_frame frame = {};
        frame.can_id = command_id_;
        frame.can_dlc = 8;
        memcpy(&frame.data[0], &velocity_des, sizeof(float));
        // frames[frame.can_id] = frame;
        frames.insert_or_assign(frame.can_id, frame);
    }
    else if(control_model_ == ControlModel::POSITION){
        float position_des = static_cast<float>(command_interfaces_[COMMAND_PV_POSITION_INDEX]);
        float velocity_des = static_cast<float>(command_interfaces_[COMMAND_PV_VELOCITY_INDEX]);

        if(turncounter_ptr_ != nullptr){
            position_des = position_des * turncounter_rate_;
            velocity_des = velocity_des * turncounter_rate_;
        }

        if(reverse_){
            position_des = -position_des;
            velocity_des = -velocity_des;
        }
        can_frame frame = {};
        frame.can_id = command_id_;
        frame.can_dlc = 8;
        memcpy(&frame.data[0], &position_des, sizeof(float));
        memcpy(&frame.data[4], &velocity_des, sizeof(float));
        frames.insert_or_assign(frame.can_id, frame);

    }
    else if(control_model_ == ControlModel::MIT){
        float position_des = static_cast<float>(command_interfaces_[COMMAND_MIT_POSITION_INDEX]);
        float velocity_des = static_cast<float>(command_interfaces_[COMMAND_MIT_VELOCITY_INDEX]);
        float torque_ff = static_cast<float>(command_interfaces_[COMMAND_MIT_TORQUE_INDEX]);
        float kp = static_cast<float>(command_interfaces_[COMMAND_MIT_KP_INDEX]);
        float kd = static_cast<float>(command_interfaces_[COMMAND_MIT_KD_INDEX]);

        //  对所有命令进行限制
        position_des = std::clamp(position_des, limits_.MinPosition, limits_.MaxPosition);
        velocity_des = std::clamp(velocity_des, limits_.MinVelocity, limits_.MaxVelocity);
        torque_ff = std::clamp(torque_ff, limits_.MinTorque, limits_.MaxTorque);
        kp = std::clamp(kp, 0.0f, limits_.MaxKp);
        kd = std::clamp(kd, 0.0f, limits_.MaxKd);

        if(turncounter_ptr_ != nullptr){
            position_des = position_des * turncounter_rate_;
            velocity_des = velocity_des * turncounter_rate_;
            torque_ff = torque_ff / turncounter_rate_;
        }

        if(reverse_){
            position_des = -position_des;
            velocity_des = -velocity_des;
            torque_ff = -torque_ff;
        }

        torque_ff /= synchronousbelt_efficiency_;

        uint16_t position_des_int = float_to_uint(position_des, limits_.MinPosition, limits_.MaxPosition, 16);
        uint16_t velocity_des_int = float_to_uint(velocity_des, limits_.MinVelocity, limits_.MaxVelocity, 12);
        uint16_t kp_int = float_to_uint(kp, 0.0f, limits_.MaxKp, 12);
        uint16_t kd_int = float_to_uint(kd, 0.0f, limits_.MaxKd, 12);
        uint16_t torque_ff_int = float_to_uint(torque_ff, limits_.MinTorque, limits_.MaxTorque, 12);

        // 打包
        can_frame frame = {};
        frame.can_id = command_id_;
        frame.can_dlc = 8;

        frame.data[0] = position_des_int >> 8;
        frame.data[1] = position_des_int & 0xFF;
        frame.data[2] = velocity_des_int >> 4;
        frame.data[3] = ((velocity_des_int & 0x0F) << 4) | (kp_int >> 8);
        frame.data[4] = kp_int & 0xFF;
        frame.data[5] = kd_int >> 4;
        frame.data[6] = ((kd_int & 0x0F) << 4) | (torque_ff_int >> 8);
        frame.data[7] = torque_ff_int & 0xFF;

        frames.insert_or_assign(frame.can_id, frame);

    }
    else if(control_model_ == ControlModel::EFFORT){
        float effort_des = static_cast<float>(command_interfaces_[COMMAND_E_EFFORT_INDEX]);
        if(reverse_){
            effort_des = -effort_des;
        }

        effort_des = std::clamp(effort_des, limits_.MinTorque, limits_.MaxTorque);

        if(turncounter_ptr_ != nullptr){
            effort_des = effort_des / turncounter_rate_;
        }

        effort_des /= synchronousbelt_efficiency_;

        uint16_t effort_des_int = float_to_uint(effort_des, limits_.MinTorque, limits_.MaxTorque, 12);

        can_frame frame = {};

        memset(&frame.data, 0, sizeof(frame.data));

        frame.can_id = command_id_;
        frame.can_dlc = 8;

        frame.data[6] = (effort_des_int >> 8) & 0x0F;
        frame.data[7] = effort_des_int & 0xFF;

        frames.insert_or_assign(frame.can_id, frame);

    }

    // 处理使能和失能
    if (external_enable_ && !enabled_){
        frames.insert_or_assign(enable_frame_.can_id, enable_frame_);
        RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 1000, "DM motor " << get_name() << " is not enabled, sending enable frame");
        return hardware_interface::return_type::OK;
    }

    if (!external_enable_ && enabled_){
        frames.insert_or_assign(disable_frame_.can_id, disable_frame_);
        RCLCPP_WARN_STREAM_THROTTLE(*get_logger(), *get_clock(), 1000, "DM motor " << get_name() << " sending disable frame");
    }

    if (error_occurred_){
        frames.insert_or_assign(clear_error_frame_.can_id, clear_error_frame_);
        RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " sending clear error frame");
        return hardware_interface::return_type::OK;
    }

    if (zero_flag_){
        frames.insert_or_assign(save_zero_position_frame_.can_id, save_zero_position_frame_);
        RCLCPP_INFO_STREAM(*get_logger(), "DM motor " << get_name() << " sending save zero position frame");
        zero_flag_ = false;
        return hardware_interface::return_type::OK;
    }

    return hardware_interface::return_type::OK;

}

std::vector<can_frame> DMMotor::get_disable_frames(){
    return {disable_frame_};
}

CallbackReturn DMMotor::get_target_receive_headers(std::vector<uint16_t>& headers){
    headers.clear();
    headers.push_back(static_cast<uint16_t>(master_id_));
    return CallbackReturn::SUCCESS;
}

DeviceState DMMotor::get_device_state() const{
    if(enabled_.load()){
        return DeviceState::ENABLED;
    }else{
        return DeviceState::DISABLED;
    }
}

CallbackReturn DMMotor::enable(){
    external_enable_.store(true);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::disable(){
    external_enable_.store(false);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::zero(){
    zero_flag_.store(true);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_configure(std::vector<can_frame>& ){
    return CallbackReturn::SUCCESS;
}
CallbackReturn DMMotor::on_activate(std::vector<can_frame>& ){
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_deactivate(std::vector<can_frame>& frames){
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_cleanup(std::vector<can_frame>& frames){
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

CallbackReturn DMMotor::on_shutdown(std::vector<can_frame>& frames){
    frames.push_back(disable_frame_);
    return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DMMotor::export_state_interfaces(){

    std::vector<hardware_interface::StateInterface> state_interfaces;
    if(state_interfaces_.size() < expected_state_interface_count_()){
        RCLCPP_ERROR(
            *get_logger(),
            "DM motor %s state interface buffer is invalid: %zu",
            get_name().c_str(),
            state_interfaces_.size()
        );
        return state_interfaces;
    }

    state_interfaces.reserve(expected_state_interface_count_());
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "position", &state_interfaces_[STATE_POSITION_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "velocity", &state_interfaces_[STATE_VELOCITY_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "effort", &state_interfaces_[STATE_EFFORT_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "temperature", &state_interfaces_[STATE_TEMPERATURE_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "temperature_rotor", &state_interfaces_[STATE_TEMPERATURE_ROTOR_INDEX]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(get_name(), "error_label", &state_interfaces_[STATE_ERROR_INDEX]));

    return state_interfaces;

}

std::vector<hardware_interface::CommandInterface> DMMotor::export_command_interfaces(){

    std::vector<hardware_interface::CommandInterface> command_interfaces;
    if(command_interfaces_.size() < expected_command_interface_count_()){
        RCLCPP_ERROR(
            *get_logger(),
            "DM motor %s command interface buffer is invalid: %zu",
            get_name().c_str(),
            command_interfaces_.size()
        );
        return command_interfaces;
    }

    // command interface
    switch (control_model_){
    case ControlModel::MIT:
        command_interfaces.reserve(5);
        command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "position_des", &command_interfaces_[COMMAND_MIT_POSITION_INDEX]));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "velocity_des", &command_interfaces_[COMMAND_MIT_VELOCITY_INDEX]));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "torque_ff", &command_interfaces_[COMMAND_MIT_TORQUE_INDEX]));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "kp", &command_interfaces_[COMMAND_MIT_KP_INDEX]));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "kd", &command_interfaces_[COMMAND_MIT_KD_INDEX]));
        break;
    case ControlModel::EFFORT:
        command_interfaces.reserve(1);
        command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "effort", &command_interfaces_[COMMAND_E_EFFORT_INDEX]));
        break;
    case ControlModel::POSITION:
        command_interfaces.reserve(2);
        command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "position", &command_interfaces_[COMMAND_PV_POSITION_INDEX]));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "velocity", &command_interfaces_[COMMAND_PV_VELOCITY_INDEX]));
        break;
    case ControlModel::VELOCITY:
        command_interfaces.reserve(1);
        command_interfaces.emplace_back(hardware_interface::CommandInterface(get_name(), "velocity", &command_interfaces_[COMMAND_V_VELOCITY_INDEX]));
        break;
    default:
        break;
    }

    return command_interfaces;
}

} // namespace RM_hardware_interface
