#include "rm_differential_controller/rm_differential_controller.hpp"

namespace RM_hardware_interface{

controller_interface::return_type RMDifferentialController::update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period){

    (void)time;
    (void)period;

    #ifdef DEBUG
    // 计算调用周期
    {    
        auto now = this->get_node()->now();
        auto call_period = (now - last_time_).seconds();
        last_time_ = now;
        // 发布调用周期
        auto msg = std_msgs::msg::Float32();
        msg.data = static_cast<float>(call_period);
        call_period_publisher_->try_publish(msg);
    }
    #endif

    double epli_theta_l = left_motor_position_counter_->update(state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0));
    double epli_theta_r = right_motor_position_counter_->update(state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0));

    double w_l = state_interfaces_[LEFT_VELOCITY_STATE_INDEX].get_optional().value_or(0.0);
    double w_r = state_interfaces_[RIGHT_VELOCITY_STATE_INDEX].get_optional().value_or(0.0);

    state_[CHAIN_ROLL_POSITION_STATE_INDEX] = zero_roll_position_ - gear_ratio_ * (epli_theta_l + epli_theta_r) * 0.5;
    state_[CHAIN_ROLL_VELOCITY_STATE_INDEX] = - gear_ratio_ * 0.5 * (w_l + w_r);
    state_[CHAIN_PITCH_POSITION_STATE_INDEX] = zero_pitch_position_ + (epli_theta_r - epli_theta_l) * 0.5;
    state_[CHAIN_PITCH_VELOCITY_STATE_INDEX] = 0.5 * (w_r - w_l);

    // 刷新状态值
    state_interfaces_values_[CHAIN_ROLL_VELOCITY_STATE_INDEX] = state_[CHAIN_ROLL_VELOCITY_STATE_INDEX];
    state_interfaces_values_[CHAIN_ROLL_POSITION_STATE_INDEX] = state_[CHAIN_ROLL_POSITION_STATE_INDEX];
    state_interfaces_values_[CHAIN_PITCH_VELOCITY_STATE_INDEX] = state_[CHAIN_PITCH_VELOCITY_STATE_INDEX];
    state_interfaces_values_[CHAIN_PITCH_POSITION_STATE_INDEX] = state_[CHAIN_PITCH_POSITION_STATE_INDEX];

    // 刷新参考值
    if(chainable_){
        reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX] = reference_interfaces_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX];
        reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX] = reference_interfaces_[CHAIN_ROLL_POSITION_COMMAND_INDEX];
        reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX] = reference_interfaces_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX];
        reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX] = reference_interfaces_[CHAIN_PITCH_POSITION_COMMAND_INDEX];
        watchdog_->reset();
    }
    else{
        auto cmd = last_command_msg_.readFromRT();
        if(cmd != nullptr){
            reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX] = cmd->roll_velocity;
            reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX] = cmd->roll_position;
            reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX] = cmd->pitch_velocity;
            reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX] = cmd->pitch_position;
            watchdog_->set_used();
        }
        else{
            // 没有收到过命令
            reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX] = 0.0;
            reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX] = 0.0;
            reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX] = 0.0;
            reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX] = 0.0;
        }

        if(watchdog_->is_triggered()){
            reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX] = 0.0;
            reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX] = state_[CHAIN_ROLL_POSITION_STATE_INDEX];
            reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX] = 0.0;
            reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX] = state_[CHAIN_PITCH_POSITION_STATE_INDEX];
        }
    }

    // 如果refer position 相较于上一次没有明显变化，并且ref的速度为0，则添加速度，使得电机保持不动
    if(
        ((((std::abs(reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX] - last_reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX]) < 1e-4 &&
        std::abs(reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX] - last_reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX]) < 1e-4) && !watchdog_->get_used()) ||
        (std::abs(reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX]) < 1e-4 &&
        std::abs(reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX]) < 1e-4)) || watchdog_->is_triggered()) && 
        (zero_state_.load() == ZERO_STATE::ZERO_OK) &&
        calculate_stable_state_()
    ){

        reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX] = 0;
        reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX] = 0;
        reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX] = stable_position_[CHAIN_ROLL_POSITION_STATE_INDEX];
        reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX] = stable_position_[CHAIN_PITCH_POSITION_STATE_INDEX];
        joint_state_.store(JointState::STABLE);
    }
    else{
        joint_state_.store(JointState::MOVING);
        stable_position_ = state_;
    }

    // 按照移动的方向给 VOLICITY 定义新的符号
    reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX] = std::copysign(reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX], 
        reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX] - state_[CHAIN_ROLL_POSITION_STATE_INDEX]);
    reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX] = std::copysign(reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX], 
        reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX] - state_[CHAIN_PITCH_POSITION_STATE_INDEX]);

    // 按照 zero 的状态
    switch (zero_state_.load()) {
        case ZERO_STATE::ZERO_FAIL:

            process_zero_failure_();
            break;
        case ZERO_STATE::ZERO_INPROGRESS:
            try{
                process_zero_();
                zero_call_attempts_=0;
            }
            catch(const std::exception & e){
                RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialController: zero process error: %s", e.what());
                zero_state_.store(ZERO_STATE::ZERO_FAIL);
            }
            break;
        case ZERO_STATE::ZERO_FORCE:
            try{
                process_force_zero_();
                zero_call_attempts_=0;
            }
            catch(const std::exception & e){
                RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialController: force zero process error: %s", e.what());
                zero_state_.store(ZERO_STATE::ZERO_FAIL);
            }
            break;
        case ZERO_STATE::ZERO_OK:
            process_command_();
            zero_call_attempts_=0;
            break;
        default:
            RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialController: unknown zero state!");
            zero_state_.store(ZERO_STATE::ZERO_FAIL);
            break;
    }

    // try_publish state
    if(debug_mode_){
        try{
            std_msgs::msg::Float32 msg;
            msg.data = state_[CHAIN_PITCH_POSITION_STATE_INDEX];
            pitch_state_position_pub_->try_publish(msg);
            msg.data = state_[CHAIN_PITCH_VELOCITY_STATE_INDEX];
            pitch_state_velocity_pub_->try_publish(msg);
            msg.data = state_[CHAIN_ROLL_POSITION_STATE_INDEX];
            roll_state_position_pub_->try_publish(msg);
            msg.data = state_[CHAIN_ROLL_VELOCITY_STATE_INDEX];
            roll_state_velocity_pub_->try_publish(msg);

            msg.data = reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX];
            pitch_ref_position_pub_->try_publish(msg);
            msg.data = reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX];
            pitch_ref_velocity_pub_->try_publish(msg);
            msg.data = reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX];
            roll_ref_position_pub_->try_publish(msg);
            msg.data = reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX];
            roll_ref_velocity_pub_->try_publish(msg);

            // 发布展开的路程
            msg.data = epli_theta_l;
            left_wheel_travel_pub_->try_publish(msg);
            msg.data = epli_theta_r;
            right_wheel_travel_pub_->try_publish(msg);

            // try_publish is_zero
            std_msgs::msg::Int8 zero_msg;
            zero_msg.data = static_cast<int8_t>(zero_state_.load());
            is_zero_pub_->try_publish(zero_msg);

            // try_publish joint_state
            std_msgs::msg::Int8 joint_state_msg;
            joint_state_msg.data = static_cast<int8_t>(joint_state_.load());
            joint_state_pub_->try_publish(joint_state_msg);



        }
        catch(const std::exception & e){
            RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialController: try_publish state error: %s", e.what());
        }
    }


    #ifdef DEBUG
    // 发布电机相关调试信息
    try{
        std_msgs::msg::Float32 msg;
        msg.data = command_interfaces_[LEFT_POSITION_COMMAND_INDEX].get_optional().value_or(0.0);
        motor_left_ref_position_pub_->try_publish(msg);
        msg.data = command_interfaces_[LEFT_VELOCITY_COMMAND_INDEX].get_optional().value_or(0.0);
        motor_left_ref_velocity_pub_->try_publish(msg);
        msg.data = state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0);
        motor_left_state_position_pub_->try_publish(msg);
        msg.data = state_interfaces_[LEFT_VELOCITY_STATE_INDEX].get_optional().value_or(0.0);
        motor_left_state_velocity_pub_->try_publish(msg);
        msg.data = command_interfaces_[RIGHT_POSITION_COMMAND_INDEX].get_optional().value_or(0.0);
        motor_right_ref_position_pub_->try_publish(msg);
        msg.data = command_interfaces_[RIGHT_VELOCITY_COMMAND_INDEX].get_optional().value_or(0.0);
        motor_right_ref_velocity_pub_->try_publish(msg);
        msg.data = state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0);
        motor_right_state_position_pub_->try_publish(msg);
        msg.data = state_interfaces_[RIGHT_VELOCITY_STATE_INDEX].get_optional().value_or(0.0);
        motor_right_state_velocity_pub_->try_publish(msg);
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialController: try_publish motor debug error: %s", e.what());
    }
    #endif

    last_process_zero_left_position_ = state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0);
    last_process_zero_right_position_ = state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0);

    last_reference_ = reference_;

    return controller_interface::return_type::OK;
}

void RMDifferentialController::process_zero_(){

    static const double eps = 1e-4;

    std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
    auto now = this->get_node()->get_clock()->now();
    // 判断是否超时
    if((now - zero_start_time_).seconds() > params_.zero_timeout){
        RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialController: zero timeout!");
        zero_state_.store(ZERO_STATE::ZERO_FAIL);
        return;
    }
    bool is_enabled = true;
    // 判断是否使能
    if(std::abs(state_interfaces_[LEFT_EFFORT_STATE_INDEX].get_optional().value_or(0.0)) < effort_enable_threshold_ ||
       std::abs(state_interfaces_[RIGHT_EFFORT_STATE_INDEX].get_optional().value_or(0.0)) < effort_enable_threshold_){
        // 力矩不够，无法置零
        zero_effort_not_enable_attempts_ ++;
        RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 30, 
            "RMDifferentialController: zero effort not enable (left: %.4f, right: %.4f), attempt %d",
            state_interfaces_[LEFT_EFFORT_STATE_INDEX].get_optional().value_or(0.0),
            state_interfaces_[RIGHT_EFFORT_STATE_INDEX].get_optional().value_or(0.0),
            zero_effort_not_enable_attempts_);
        is_enabled = false;
    }

    // 如果发现一个还在转，另一个没转了，直接false
    if((std::abs(state_interfaces_[LEFT_VELOCITY_STATE_INDEX].get_optional().value_or(0.0)) > eps &&
        std::abs(state_interfaces_[RIGHT_VELOCITY_STATE_INDEX].get_optional().value_or(0.0)) < eps) ||
       (std::abs(state_interfaces_[RIGHT_VELOCITY_STATE_INDEX].get_optional().value_or(0.0)) > eps &&
        std::abs(state_interfaces_[LEFT_VELOCITY_STATE_INDEX].get_optional().value_or(0.0)) < eps)){
        zero_one_motor_stall_attempts_++;
        if (zero_one_motor_stall_attempts_ >= 1000){
            RCLCPP_WARN(this->get_node()->get_logger(), "RMDifferentialController: zero state fail due to one motor stop but the other is still running, please set zero or check the hardware!");
            zero_state_.store(ZERO_STATE::ZERO_FAIL);
            // 将命令置零，检查返回值
            if(!command_interfaces_[LEFT_VELOCITY_COMMAND_INDEX].set_value(0.0)){
                RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                    "RMDifferentialController: failed to set LEFT_VELOCITY_COMMAND_INDEX during zero stall handling");
            }
            if(!command_interfaces_[RIGHT_VELOCITY_COMMAND_INDEX].set_value(0.0)){
                RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                    "RMDifferentialController: failed to set RIGHT_VELOCITY_COMMAND_INDEX during zero stall handling");
            }
            if(!command_interfaces_[LEFT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0))){
                RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                    "RMDifferentialController: failed to set LEFT_POSITION_COMMAND_INDEX during zero stall handling");
            }
            if(!command_interfaces_[RIGHT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0))){
                RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                    "RMDifferentialController: failed to set RIGHT_POSITION_COMMAND_INDEX during zero stall handling");
            }
            return;
        }
    }
    else{
        zero_one_motor_stall_attempts_ = 0;
    }

    zero_effort_not_enable_attempts_ = 0;

    if(!command_interfaces_[LEFT_VELOCITY_COMMAND_INDEX].set_value(zero_velocity_)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMDifferentialController: failed to set LEFT_VELOCITY_COMMAND_INDEX during zero process");
    }
    if(!command_interfaces_[RIGHT_VELOCITY_COMMAND_INDEX].set_value(zero_velocity_)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMDifferentialController: failed to set RIGHT_VELOCITY_COMMAND_INDEX during zero process");
    }
    if(!command_interfaces_[LEFT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0) - zero_delta_position_)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMDifferentialController: failed to set LEFT_POSITION_COMMAND_INDEX during zero process");
    }
    if(!command_interfaces_[RIGHT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0) + zero_delta_position_)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMDifferentialController: failed to set RIGHT_POSITION_COMMAND_INDEX during zero process");
    }

    if (std::abs(state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0) - last_process_zero_left_position_) < eps &&
         std::abs(state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0) - last_process_zero_right_position_) < eps && is_enabled) {
        // 位置没有变化，到达限位
        zero_reach_limit_attempts_++;

        // 输出置零进度
        RCLCPP_INFO_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 50,
            "RMDifferentialController: zero in progress... (%d/%d)",
            zero_reach_limit_attempts_, zero_reach_limit_attempts_threshold_);
    }

    if (zero_reach_limit_attempts_ >= zero_reach_limit_attempts_threshold_){
        zero_state_.store(ZERO_STATE::ZERO_OK);
        left_motor_position_counter_->reset(state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0));
        right_motor_position_counter_->reset(state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0));
        // 将命令全部清零
        if(!command_interfaces_[LEFT_VELOCITY_COMMAND_INDEX].set_value(0.0)){
            RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMDifferentialController: failed to set LEFT_VELOCITY_COMMAND_INDEX when zero reached limit");
        }
        if(!command_interfaces_[RIGHT_VELOCITY_COMMAND_INDEX].set_value(0.0)){
            RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMDifferentialController: failed to set RIGHT_VELOCITY_COMMAND_INDEX when zero reached limit");
        }
        if(!command_interfaces_[LEFT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0))){
            RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMDifferentialController: failed to set LEFT_POSITION_COMMAND_INDEX when zero reached limit");
        }
        if(!command_interfaces_[RIGHT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0))){
            RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMDifferentialController: failed to set RIGHT_POSITION_COMMAND_INDEX when zero reached limit");
        }

        stable_position_[CHAIN_ROLL_POSITION_STATE_INDEX] = zero_roll_position_ * 0.9;
        stable_position_[CHAIN_ROLL_VELOCITY_STATE_INDEX] = 0.0;
        stable_position_[CHAIN_PITCH_POSITION_STATE_INDEX] = zero_pitch_position_ * 0.9;
        stable_position_[CHAIN_PITCH_VELOCITY_STATE_INDEX] = 0.0;
        
        RCLCPP_INFO(this->get_node()->get_logger(), "RMDifferentialController: zero success!");
        return;
    }

}

void RMDifferentialController::process_command_(){

    double left_velocity = -reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX] - reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX] / gear_ratio_;
    double right_velocity = reference_[CHAIN_PITCH_VELOCITY_COMMAND_INDEX] - reference_[CHAIN_ROLL_VELOCITY_COMMAND_INDEX] / gear_ratio_;

    double delta_P = reference_[CHAIN_PITCH_POSITION_COMMAND_INDEX] - state_[CHAIN_PITCH_POSITION_STATE_INDEX];
    double delta_R = reference_[CHAIN_ROLL_POSITION_COMMAND_INDEX] - state_[CHAIN_ROLL_POSITION_STATE_INDEX];

    double delta_left_position = -delta_P - delta_R / gear_ratio_;
    double delta_right_position = delta_P - delta_R / gear_ratio_;

    delta_right_position = std::clamp(delta_right_position, -maximum_rotational_range_*0.45, maximum_rotational_range_*0.45);
    delta_left_position = std::clamp(delta_left_position, -maximum_rotational_range_*0.45, maximum_rotational_range_*0.45);

    if(!command_interfaces_[LEFT_VELOCITY_COMMAND_INDEX].set_value(left_velocity)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMDifferentialController: failed to set LEFT_VELOCITY_COMMAND_INDEX in process_command_");
    }
    if(!command_interfaces_[RIGHT_VELOCITY_COMMAND_INDEX].set_value(right_velocity)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMDifferentialController: failed to set RIGHT_VELOCITY_COMMAND_INDEX in process_command_");
    }
    if(!command_interfaces_[LEFT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0) + delta_left_position)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMDifferentialController: failed to set LEFT_POSITION_COMMAND_INDEX in process_command_");
    }
    if(!command_interfaces_[RIGHT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0) + delta_right_position)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMDifferentialController: failed to set RIGHT_POSITION_COMMAND_INDEX in process_command_");
    }

    return;

}

void RMDifferentialController::process_zero_failure_(){
    zero_call_attempts_ += 1;
    if(zero_call_attempts_ >= 1000){
        zero_call_attempts_ = 0;
        RCLCPP_WARN(this->get_node()->get_logger(), "RMDifferentialController: zero state fail, please set zero or check the hardware!");
    }

    // 将命令接口全部清零，检查返回值
    if(!command_interfaces_[LEFT_VELOCITY_COMMAND_INDEX].set_value(0.0)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialController: failed to set LEFT_VELOCITY_COMMAND_INDEX during zero failure handling");
    }
    if(!command_interfaces_[RIGHT_VELOCITY_COMMAND_INDEX].set_value(0.0)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialController: failed to set RIGHT_VELOCITY_COMMAND_INDEX during zero failure handling");
    }
    if(!command_interfaces_[LEFT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0))){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialController: failed to set LEFT_POSITION_COMMAND_INDEX during zero failure handling");
    }
    if(!command_interfaces_[RIGHT_POSITION_COMMAND_INDEX].set_value(state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0))){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialController: failed to set RIGHT_POSITION_COMMAND_INDEX during zero failure handling");
    }

}

void RMDifferentialController::process_force_zero_(){

    // 直接置零
    try{
        left_motor_position_counter_->reset(state_interfaces_[LEFT_POSITION_STATE_INDEX].get_optional().value_or(0.0));
        right_motor_position_counter_->reset(state_interfaces_[RIGHT_POSITION_STATE_INDEX].get_optional().value_or(0.0));
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialController: force zero reset error: %s", e.what());
        zero_state_.store(ZERO_STATE::ZERO_FAIL);
        return;
    }

    stable_position_[CHAIN_ROLL_POSITION_STATE_INDEX] = zero_roll_position_;
    stable_position_[CHAIN_ROLL_VELOCITY_STATE_INDEX] = 0.0;
    stable_position_[CHAIN_PITCH_POSITION_STATE_INDEX] = zero_pitch_position_;
    stable_position_[CHAIN_PITCH_VELOCITY_STATE_INDEX] = 0.0;
    
    RCLCPP_INFO(this->get_node()->get_logger(), "RMDifferentialController: force zero success!");
    zero_state_.store(ZERO_STATE::ZERO_OK);

}

bool RMDifferentialController::calculate_stable_state_(){

    double delta_P = stable_position_[CHAIN_PITCH_POSITION_COMMAND_INDEX] - state_[CHAIN_PITCH_POSITION_STATE_INDEX];
    double delta_R = stable_position_[CHAIN_ROLL_POSITION_COMMAND_INDEX] - state_[CHAIN_ROLL_POSITION_STATE_INDEX];

    double delta_left_position = -delta_P - delta_R / gear_ratio_;
    double delta_right_position = delta_P - delta_R / gear_ratio_;

    return std::abs(delta_left_position) < maximum_rotational_range_*0.8 &&
           std::abs(delta_right_position) < maximum_rotational_range_*0.8;

}

} // namespace RM_hardware_interface