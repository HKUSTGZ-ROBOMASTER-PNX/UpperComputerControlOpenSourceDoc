#include "rm_differential_effort_controller/rm_differential_effort_controller.hpp"

#include <algorithm>

namespace RM_hardware_interface{

void RMDifferentialEffortController::enter_post_zero_hold_(){
    pitch_command_effort_ = 0.0;
    roll_command_effort_ = 0.0;
    motor_left_command_effort_ = 0.0;
    motor_right_command_effort_ = 0.0;

    if(!watchdog_){
        return;
    }

    if(chainable_){
        wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
        if(reference_interfaces_.size() >= 2){
            reference_interfaces_[EXPORT_PITCH_COMMAND_EFFORT_INDEX_] = 0.0;
            reference_interfaces_[EXPORT_ROLL_COMMAND_EFFORT_INDEX_] = 0.0;
        }
    }
    else{
        command_buffer_.writeFromNonRT(rm_controller_interface::msg::EndDifferentialEffortCommand());
        command_received_.store(false, std::memory_order_relaxed);
        wait_for_fresh_command_after_zero_.store(true, std::memory_order_relaxed);
    }

    watchdog_->reset();
}

void RMDifferentialEffortController::apply_motor_command_saturation_(){
    if(max_motor_effort_command_ <= 0.0){
        return;
    }
    motor_left_command_effort_ = std::clamp(motor_left_command_effort_, -max_motor_effort_command_, max_motor_effort_command_);
    motor_right_command_effort_ = std::clamp(motor_right_command_effort_, -max_motor_effort_command_, max_motor_effort_command_);
}

bool RMDifferentialEffortController::update_motor_states_(){

    // 读取电机状态

    // 获取所有的optional
    auto left_position_opt = state_interfaces_[READ_MOTOR_LEFT_POSITION_INDEX_].get_optional();
    auto right_position_opt = state_interfaces_[READ_MOTOR_RIGHT_POSITION_INDEX_].get_optional();
    auto left_velocity_opt = state_interfaces_[READ_MOTOR_LEFT_VELOCITY_INDEX_].get_optional();
    auto right_velocity_opt = state_interfaces_[READ_MOTOR_RIGHT_VELOCITY_INDEX_].get_optional();
    auto left_effort_opt = state_interfaces_[READ_MOTOR_LEFT_EFFORT_INDEX_].get_optional();
    auto right_effort_opt = state_interfaces_[READ_MOTOR_RIGHT_EFFORT_INDEX_].get_optional();

    // 检查是否都有效
    if(!left_position_opt.has_value() || !right_position_opt.has_value() ||
       !left_velocity_opt.has_value() || !right_velocity_opt.has_value() ||
       !left_effort_opt.has_value() || !right_effort_opt.has_value()){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 1000,
            "RMDifferentialEffortController: failed to get motor states from state interfaces");
        return false;
    }

    // 更新电机状态
    motor_left_state_position_ = left_position_opt.value();
    motor_right_state_position_ = right_position_opt.value();
    motor_left_state_expand_position_ = motor_left_circle_counter_->update(motor_left_state_position_);
    motor_right_state_expand_position_ = motor_right_circle_counter_->update(motor_right_state_position_);
    motor_left_state_velocity_ = left_velocity_opt.value();
    motor_right_state_velocity_ = right_velocity_opt.value();
    motor_left_state_effort_ = left_effort_opt.value();
    motor_right_state_effort_ = right_effort_opt.value();
    if(!std::isfinite(motor_left_state_expand_position_) ||
       !std::isfinite(motor_right_state_expand_position_) ||
       !std::isfinite(motor_left_state_velocity_) ||
       !std::isfinite(motor_right_state_velocity_) ||
       !std::isfinite(motor_left_state_effort_) ||
       !std::isfinite(motor_right_state_effort_)){
        RCLCPP_ERROR_THROTTLE(
            this->get_node()->get_logger(),
            *this->get_node()->get_clock(),
            1000,
            "RMDifferentialEffortController: non-finite motor state detected");
        return false;
    }

    // 获取export的命令
    roll_command_effort_ = 0.0;
    pitch_command_effort_ = 0.0;

    if(!chainable_){
        if(wait_for_fresh_command_after_zero_.load(std::memory_order_relaxed) &&
           !command_received_.load(std::memory_order_relaxed)){
            watchdog_->reset();
        }
        else{
            wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
            if(command_received_.load(std::memory_order_relaxed)){
                auto command_p = command_buffer_.readFromRT();
                if(command_p){
                    roll_command_effort_ = command_p->roll_effort;
                    pitch_command_effort_ = command_p->pitch_effort;
                }
                watchdog_->set_used();
                if(watchdog_->is_triggered()){
                    RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 1000,
                        "RMDifferentialEffortController: command watchdog triggered, setting command to zero");
                    roll_command_effort_ = 0.0;
                    pitch_command_effort_ = 0.0;
                }
            }
            else{
                watchdog_->reset();
            }
        }
    }
    else{
        roll_command_effort_ = reference_interfaces_[EXPORT_ROLL_COMMAND_EFFORT_INDEX_];
        pitch_command_effort_ = reference_interfaces_[EXPORT_PITCH_COMMAND_EFFORT_INDEX_];
    }
    if(!std::isfinite(roll_command_effort_) || !std::isfinite(pitch_command_effort_)){
        RCLCPP_ERROR_THROTTLE(
            this->get_node()->get_logger(),
            *this->get_node()->get_clock(),
            1000,
            "RMDifferentialEffortController: non-finite command effort detected");
        return false;
    }

    // 按照公式更新当前的pitch和roll位置速度
    pitch_state_position_ = zero_pitch_position_ + ((motor_left_state_expand_position_ + motor_right_state_expand_position_) / 2.0) * (inverse_pitch_ ? -1.0 : 1.0);
    roll_state_position_ = zero_roll_position_ + ((motor_right_state_expand_position_ - motor_left_state_expand_position_) * gear_ratio_ / 2.0) * (inverse_roll_ ? -1.0 : 1.0);
    pitch_state_velocity_ = ((motor_left_state_velocity_ + motor_right_state_velocity_) / 2.0) * (inverse_pitch_ ? -1.0 : 1.0);
    roll_state_velocity_ = ((motor_right_state_velocity_ - motor_left_state_velocity_) * gear_ratio_ / 2.0) * (inverse_roll_ ? -1.0 : 1.0);
    pitch_state_effort_ = (motor_left_state_effort_ + motor_right_state_effort_) * (inverse_pitch_ ? -1.0 : 1.0) * pitch_joint_torque_transfer_coefficient_;
    roll_state_effort_ = (motor_right_state_effort_ - motor_left_state_effort_) / gear_ratio_ * (inverse_roll_ ? -1.0 : 1.0) * roll_joint_torque_transfer_coefficient_;

    motor_left_command_effort_ = (pitch_command_effort_ / pitch_joint_torque_transfer_coefficient_ * (inverse_pitch_ ? -1.0 : 1.0) - roll_command_effort_ / roll_joint_torque_transfer_coefficient_ * gear_ratio_ * (inverse_roll_ ? -1.0 : 1.0)) / 2.0;
    motor_right_command_effort_ = (pitch_command_effort_ / pitch_joint_torque_transfer_coefficient_ * (inverse_pitch_ ? -1.0 : 1.0) + roll_command_effort_ / roll_joint_torque_transfer_coefficient_ * gear_ratio_ * (inverse_roll_ ? -1.0 : 1.0)) / 2.0;
    if(!std::isfinite(motor_left_command_effort_) || !std::isfinite(motor_right_command_effort_)){
        RCLCPP_ERROR_THROTTLE(
            this->get_node()->get_logger(),
            *this->get_node()->get_clock(),
            1000,
            "RMDifferentialEffortController: non-finite motor command generated");
        return false;
    }
    apply_motor_command_saturation_();

    // 写入EXPORT的state
    state_interfaces_values_[EXPORT_PITCH_STATE_POSITION_INDEX_] = pitch_state_position_;
    state_interfaces_values_[EXPORT_ROLL_STATE_POSITION_INDEX_] = roll_state_position_;
    state_interfaces_values_[EXPORT_PITCH_STATE_VELOCITY_INDEX_] = pitch_state_velocity_;
    state_interfaces_values_[EXPORT_ROLL_STATE_VELOCITY_INDEX_] = roll_state_velocity_;
    state_interfaces_values_[EXPORT_PITCH_STATE_EFFORT_INDEX_] = pitch_state_effort_;
    state_interfaces_values_[EXPORT_ROLL_STATE_EFFORT_INDEX_] = roll_state_effort_;

    return true;
}

void RMDifferentialEffortController::publish_debug_info_(){
    // 发布debug信息
    if(debug_motor_left_state_position_pub_ && debug_motor_left_state_position_pub_->trylock()){
        debug_motor_left_state_position_pub_->msg_.data = static_cast<float>(motor_left_state_position_);
        debug_motor_left_state_position_pub_->unlockAndPublish();
    }
    if(debug_motor_left_state_velocity_pub_ && debug_motor_left_state_velocity_pub_->trylock()){
        debug_motor_left_state_velocity_pub_->msg_.data = static_cast<float>(motor_left_state_velocity_);
        debug_motor_left_state_velocity_pub_->unlockAndPublish();
    }
    if(debug_motor_left_state_effort_pub_ && debug_motor_left_state_effort_pub_->trylock()){
        debug_motor_left_state_effort_pub_->msg_.data = static_cast<float>(motor_left_state_effort_);
        debug_motor_left_state_effort_pub_->unlockAndPublish();
    }
    if(debug_motor_right_state_position_pub_ && debug_motor_right_state_position_pub_->trylock()){
        debug_motor_right_state_position_pub_->msg_.data = static_cast<float>(motor_right_state_position_);
        debug_motor_right_state_position_pub_->unlockAndPublish();
    }
    if(debug_motor_right_state_velocity_pub_ && debug_motor_right_state_velocity_pub_->trylock()){
        debug_motor_right_state_velocity_pub_->msg_.data = static_cast<float>(motor_right_state_velocity_);
        debug_motor_right_state_velocity_pub_->unlockAndPublish();
    }
    if(debug_motor_right_state_effort_pub_ && debug_motor_right_state_effort_pub_->trylock()){
        debug_motor_right_state_effort_pub_->msg_.data = static_cast<float>(motor_right_state_effort_);
        debug_motor_right_state_effort_pub_->unlockAndPublish();
    }

    if(debug_motor_left_command_effort_pub_ && debug_motor_left_command_effort_pub_->trylock()){
        debug_motor_left_command_effort_pub_->msg_.data = static_cast<float>(motor_left_command_effort_);
        debug_motor_left_command_effort_pub_->unlockAndPublish();
    }
    if(debug_motor_right_command_effort_pub_ && debug_motor_right_command_effort_pub_->trylock()){
        debug_motor_right_command_effort_pub_->msg_.data = static_cast<float>(motor_right_command_effort_);
        debug_motor_right_command_effort_pub_->unlockAndPublish();
    }

    if(debug_pitch_command_effort_pub_ && debug_pitch_command_effort_pub_->trylock()){
        debug_pitch_command_effort_pub_->msg_.data = static_cast<float>(pitch_command_effort_);
        debug_pitch_command_effort_pub_->unlockAndPublish();
    }
    if(debug_roll_command_effort_pub_ && debug_roll_command_effort_pub_->trylock()){
        debug_roll_command_effort_pub_->msg_.data = static_cast<float>(roll_command_effort_);
        debug_roll_command_effort_pub_->unlockAndPublish();
    }

    if(debug_pitch_state_position_pub_ && debug_pitch_state_position_pub_->trylock()){
        debug_pitch_state_position_pub_->msg_.data = static_cast<float>(pitch_state_position_);
        debug_pitch_state_position_pub_->unlockAndPublish();
    }
    if(debug_pitch_state_velocity_pub_ && debug_pitch_state_velocity_pub_->trylock()){
        debug_pitch_state_velocity_pub_->msg_.data = static_cast<float>(pitch_state_velocity_);
        debug_pitch_state_velocity_pub_->unlockAndPublish();
    }
    if(debug_pitch_state_effort_pub_ && debug_pitch_state_effort_pub_->trylock()){
        debug_pitch_state_effort_pub_->msg_.data = static_cast<float>(pitch_state_effort_);
        debug_pitch_state_effort_pub_->unlockAndPublish();
    }
    if(debug_roll_state_position_pub_ && debug_roll_state_position_pub_->trylock()){
        debug_roll_state_position_pub_->msg_.data = static_cast<float>(roll_state_position_);
        debug_roll_state_position_pub_->unlockAndPublish();
    }
    if(debug_roll_state_velocity_pub_ && debug_roll_state_velocity_pub_->trylock()){
        debug_roll_state_velocity_pub_->msg_.data = static_cast<float>(roll_state_velocity_);
        debug_roll_state_velocity_pub_->unlockAndPublish();
    }
    if(debug_roll_state_effort_pub_ && debug_roll_state_effort_pub_->trylock()){
        debug_roll_state_effort_pub_->msg_.data = static_cast<float>(roll_state_effort_);
        debug_roll_state_effort_pub_->unlockAndPublish();
    }
    if(debug_motor_left_state_expand_position_pub_ && debug_motor_left_state_expand_position_pub_->trylock()){
        debug_motor_left_state_expand_position_pub_->msg_.data = static_cast<float>(motor_left_state_expand_position_);
        debug_motor_left_state_expand_position_pub_->unlockAndPublish();
    }
    if(debug_motor_right_state_expand_position_pub_ && debug_motor_right_state_expand_position_pub_->trylock()){
        debug_motor_right_state_expand_position_pub_->msg_.data = static_cast<float>(motor_right_state_expand_position_);
        debug_motor_right_state_expand_position_pub_->unlockAndPublish();
    }
}

controller_interface::return_type RMDifferentialEffortController::update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period){
    static rclcpp::Time last_time;

    auto state = zero_state_.load();

    if(!update_motor_states_()){
        // 命令接口直接全部输入0
        state = ZERO_STATE::INTERNAL_READ_ERROR;
    }

    controller_interface::return_type ret;

    switch (state){
        case ZERO_STATE::ZERO_INPROGRESS:
            ret = process_zero_(time, period);
            break;
        case ZERO_STATE::ZERO_FAIL:
            ret = process_zero_failure_(time, period);
            break;
        case ZERO_STATE::ZERO_FORCE:
            ret = process_force_zero_(time, period);
            break;
        case ZERO_STATE::ZERO_OK:
            ret = process_command_(time, period);
            break;
        case ZERO_STATE::INTERNAL_READ_ERROR:
        default:
            ret = process_internal_read_error_(time, period);
            break;
    }

    if(debug_mode_){

        publish_debug_info_();

        auto dt = (get_node()->now() - time).seconds();
        if(debug_time_loop_pub_ && debug_time_loop_pub_->trylock()){
            debug_time_loop_pub_->msg_.data = static_cast<float>(dt);
            debug_time_loop_pub_->unlockAndPublish();
        }
        if(last_time.get_clock_type() == time.get_clock_type() && debug_callinterval_pub_ && debug_callinterval_pub_->trylock()){
            debug_callinterval_pub_->msg_.data = static_cast<float>((time - last_time).seconds());
            debug_callinterval_pub_->unlockAndPublish();
        }
        last_time = time;
    }

    // pub zero state
    state = zero_state_.load();
    if(zero_state_pub_ && zero_state_pub_->trylock()){
        zero_state_pub_->msg_.data = static_cast<int8_t>(state);
        zero_state_pub_->unlockAndPublish();
    }

    return ret;
}

controller_interface::return_type RMDifferentialEffortController::process_internal_read_error_(const rclcpp::Time & time, const rclcpp::Duration & period){
    (void)time;
    (void)period;

    // 读取错误，命令接口全部置0
    if(!command_interfaces_[WRITE_MOTOR_LEFT_EFFORT_INDEX_].set_value(0.0)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: internal read error failed to set left effort to 0.0 !");
    }
    if(!command_interfaces_[WRITE_MOTOR_RIGHT_EFFORT_INDEX_].set_value(0.0)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: internal read error failed to set right effort to 0.0 !");
    }

    // 覆写
    motor_left_command_effort_ = 0.0;
    motor_right_command_effort_ = 0.0;

    return controller_interface::return_type::OK;
}

controller_interface::return_type RMDifferentialEffortController::process_zero_(const rclcpp::Time & time, const rclcpp::Duration & period){
    (void)time;
    (void)period;

    // 检查置零边界条件
    std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
    if((time - zero_start_time_).seconds() > params_.zero_timeout){
        RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialEffortController: zero timeout reached, setting ZERO_FAIL state.");
        zero_state_.store(ZERO_STATE::ZERO_FAIL);
        return controller_interface::return_type::OK;
    }

    auto check_stable = [&](double previous_position, double current_position){
        double delta = std::abs(current_position - previous_position);
        if(delta > params_.maximum_rotational_range / 2.0){
            delta = params_.maximum_rotational_range - delta;
        }
        return delta < params_.zero_position_tolerance;
    };

    if(check_stable(previous_zero_motor_left_position_, motor_left_state_position_) &&
       check_stable(previous_zero_motor_right_position_, motor_right_state_position_) &&
       (std::abs(motor_left_state_effort_ - zero_left_effort_) < params_.zero_effort_threshold) &&
       (std::abs(motor_right_state_effort_ - zero_right_effort_) < params_.zero_effort_threshold)){
        zero_reach_limit_attempts_++;
        // 每 10% 次打印一次
        if(params_.zero_stable_count < 10 || zero_reach_limit_attempts_ % (params_.zero_stable_count / 10) == 0){
            RCLCPP_INFO(this->get_node()->get_logger(), "RMDifferentialEffortController: zero in progress, stable detected %d/%ld", zero_reach_limit_attempts_, params_.zero_stable_count);
        }
    }
    else{

        // 清空置零
        zero_reach_limit_attempts_ = 0;

        // 输出没有通过置零的原因
        if(!check_stable(previous_zero_motor_left_position_, motor_left_state_position_)){
            RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMDifferentialEffortController: zero in progress but count stop, left motor position not stable enough.");
        }
        if(!check_stable(previous_zero_motor_right_position_, motor_right_state_position_)){
            RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMDifferentialEffortController: zero in progress but count stop, right motor position not stable enough.");
        }
        if(std::abs(motor_left_state_effort_ - zero_left_effort_) >= params_.zero_effort_threshold){
            RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMDifferentialEffortController: zero in progress but count stop, left motor effort not close to zero_left_effort.");
        }
        if(std::abs(motor_right_state_effort_ - zero_right_effort_) >= params_.zero_effort_threshold){
            RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMDifferentialEffortController: zero in progress but count stop, right motor effort not close to zero_right_effort.");
        }
    }
    previous_zero_motor_left_position_ = motor_left_state_position_;
    previous_zero_motor_right_position_ = motor_right_state_position_;

    if(zero_reach_limit_attempts_ >= params_.zero_stable_count){
        // 置零成功
        bool reset_success = true;
        try{
            motor_left_circle_counter_->reset(motor_left_state_position_);
            motor_right_circle_counter_->reset(motor_right_state_position_);

            pitch_state_position_ = zero_pitch_position_;
            roll_state_position_ = zero_roll_position_;

        }
        catch(const std::exception & e){
            RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialEffortController: zero reset error: %s", e.what());
            zero_state_.store(ZERO_STATE::ZERO_FAIL);
            reset_success = false;
        }

        if(reset_success){
            enter_post_zero_hold_();
            RCLCPP_INFO(this->get_node()->get_logger(), "RMDifferentialEffortController: zero completed successfully.");
            zero_state_.store(ZERO_STATE::ZERO_OK);
        }
    }

    // 置零过程中不发送命令
    if(!command_interfaces_[WRITE_MOTOR_LEFT_EFFORT_INDEX_].set_value(zero_left_effort_)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: zero in progress failed to set left effort to zero_effort !");
    }
    if(!command_interfaces_[WRITE_MOTOR_RIGHT_EFFORT_INDEX_].set_value(zero_right_effort_)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: zero in progress failed to set right effort to zero_effort !");
    }

    // 覆写
    motor_left_command_effort_ = zero_left_effort_;
    motor_right_command_effort_ = zero_right_effort_;

    return controller_interface::return_type::OK;
}

controller_interface::return_type RMDifferentialEffortController::process_command_(const rclcpp::Time & time, const rclcpp::Duration & period){
    (void)time;
    (void)period;

    // 正常发送命令
    if(!command_interfaces_[WRITE_MOTOR_LEFT_EFFORT_INDEX_].set_value(motor_left_command_effort_)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: failed to set left effort command!");
    }
    if(!command_interfaces_[WRITE_MOTOR_RIGHT_EFFORT_INDEX_].set_value(motor_right_command_effort_)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: failed to set right effort command!");
    }
    return controller_interface::return_type::OK;
}

controller_interface::return_type RMDifferentialEffortController::process_zero_failure_(const rclcpp::Time & time, const rclcpp::Duration & period){
    (void)time;
    (void)period;

    RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 1000, "RMDifferentialEffortController: in ZERO_FAIL state, commands set to zero.");

    // command 为0
    if(!command_interfaces_[WRITE_MOTOR_LEFT_EFFORT_INDEX_].set_value(0.0)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: force zero failed to set left effort to zero!");
    }
    if(!command_interfaces_[WRITE_MOTOR_RIGHT_EFFORT_INDEX_].set_value(0.0)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: force zero failed to set right effort to zero!");
    }

    return controller_interface::return_type::OK;
}

controller_interface::return_type RMDifferentialEffortController::process_force_zero_(const rclcpp::Time & time, const rclcpp::Duration & period){

    (void)time;
    (void)period;

    // 直接置零
    try{
        motor_left_circle_counter_->reset(motor_left_state_position_);
        motor_right_circle_counter_->reset(motor_right_state_position_);

        pitch_state_position_ = zero_pitch_position_;
        roll_state_position_ = zero_roll_position_;

    }
    catch(const std::exception & e){
        RCLCPP_ERROR(this->get_node()->get_logger(), "RMDifferentialEffortController: force zero reset error: %s", e.what());
        zero_state_.store(ZERO_STATE::ZERO_FAIL);
        return controller_interface::return_type::OK;
    }

    // command 为0
    if(!command_interfaces_[WRITE_MOTOR_LEFT_EFFORT_INDEX_].set_value(0.0)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: force zero failed to set left effort to zero!");
    }
    if(!command_interfaces_[WRITE_MOTOR_RIGHT_EFFORT_INDEX_].set_value(0.0)){
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500, "RMDifferentialEffortController: force zero failed to set right effort to zero!");
    }

    enter_post_zero_hold_();
    RCLCPP_INFO(this->get_node()->get_logger(), "RMDifferentialEffortController: force zero success!");
    zero_state_.store(ZERO_STATE::ZERO_OK);

    return controller_interface::return_type::OK;
}

} // namespace RM_hardware_interface
