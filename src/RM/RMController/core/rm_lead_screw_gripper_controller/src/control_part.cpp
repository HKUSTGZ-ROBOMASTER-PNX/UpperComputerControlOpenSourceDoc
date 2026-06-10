#include "rm_lead_screw_gripper_controller/rm_lead_screw_gripper_controller.hpp"

namespace RM_hardware_interface {

controller_interface::return_type RMLeadScrewGripperController::update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) {

    (void)time;
    (void)period;


    if(!update_gripper_state_()) {
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                        "Failed to update gripper state");
        return controller_interface::return_type::OK;
    }

    // 执行置零状态机
    switch (zero_state_) {
          case ZERO_STATE::ZERO_INPROGRESS:
          process_zero_inprogress_();
          break;

          case ZERO_STATE::ZERO_OK:
          process_zero_ok_();
          break;

          case ZERO_STATE::ZERO_FAIL:
          process_zero_fail_();
          break;

          case ZERO_STATE::ZERO_FORCE:
          process_zero_force_();
          break;
    }


    // 写入电机命令接口
    if (!command_interfaces_[WRITE_MOTOR_EFFORT_INDEX].set_value((params_.inverted ?  -motor_command_effort_ : motor_command_effort_))) {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                        "Failed to set motor effort command");
    }

    // 发布调试信息
    if (params_.debug_mode) {
          publish_debug_info_();
    }

    // 发布置零状态
    try {
        if (zero_state_publisher_ && zero_state_has_subscribers_cache_.load(std::memory_order_relaxed) &&
            zero_state_publisher_->trylock()) {
            zero_state_publisher_->msg_.data = static_cast<int8_t>(zero_state_.load());
            zero_state_publisher_->unlockAndPublish();
        }
    } catch (const std::exception & e) {
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                        "Exception during publishing zero state: %s", e.what());
    }

    // 发布夹爪状态
    try {
        if (gripper_state_publisher_ && gripper_state_has_subscribers_cache_.load(std::memory_order_relaxed) &&
            gripper_state_publisher_->trylock()) {
            gripper_state_publisher_->msg_.data = static_cast<int8_t>(gripper_state_.load());
            gripper_state_publisher_->unlockAndPublish();
        }
    } catch (const std::exception & e) {
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                        "Exception during publishing gripper state: %s", e.what());
    }

    return controller_interface::return_type::OK;
}

bool RMLeadScrewGripperController::update_gripper_state_(){
    // 读取电机状态接口
    auto motor_position_optional = state_interfaces_[READ_MOTOR_POSITION_INDEX].get_optional();
    auto motor_velocity_optional = state_interfaces_[READ_MOTOR_VELOCITY_INDEX].get_optional();
    auto motor_effort_optional = state_interfaces_[READ_MOTOR_EFFORT_INDEX].get_optional();

    if (!motor_position_optional.has_value() || !motor_velocity_optional.has_value() ||
          !motor_effort_optional.has_value()) {
          RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                            "State interfaces are not valid");
          return false;
    }

    motor_position_ = motor_position_optional.value();
    motor_velocity_ = motor_velocity_optional.value();
    motor_effort_ = motor_effort_optional.value();

    // 处理反向标志
    if (params_.inverted) {
          motor_position_ = -motor_position_;
          motor_velocity_ = -motor_velocity_;
          motor_effort_ = -motor_effort_;
    }

    // 展开电机位置
    motor_expand_position_ = circle_counter_->update(motor_position_);

    // 计算虚拟关节位置、速度、力矩
    last_gripper_position_ = gripper_position_;
    gripper_position_ = motor_expand_position_ / params_.ratio + params_.zero_position;
    gripper_velocity_ = motor_velocity_ / params_.ratio;
    gripper_effort_ = motor_effort_ * params_.ratio;

    if(params_.inverse_left_rotate_axis){
        gripper_left_position_ = params_.zero_position - motor_expand_position_ / params_.ratio;
        gripper_left_velocity_ = -motor_velocity_ / params_.ratio;
        gripper_left_effort_ = -motor_effort_ * params_.ratio;
    }
    else{
        gripper_left_position_ = motor_expand_position_ / params_.ratio + params_.zero_position;
        gripper_left_velocity_ = motor_velocity_ / params_.ratio;
        gripper_left_effort_ = motor_effort_ * params_.ratio;
    }

    if(params_.inverse_right_rotate_axis){
        gripper_right_position_ = params_.zero_position - motor_expand_position_ / params_.ratio;
        gripper_right_velocity_ = -motor_velocity_ / params_.ratio;
        gripper_right_effort_ = -motor_effort_ * params_.ratio;
    }
    else{
        gripper_right_position_ = motor_expand_position_ / params_.ratio + params_.zero_position;
        gripper_right_velocity_ = motor_velocity_ / params_.ratio;
        gripper_right_effort_ = motor_effort_ * params_.ratio;
    }

    return true;

}

void RMLeadScrewGripperController::process_zero_inprogress_() {

    // 检查 zero_commanded_
    if (zero_commanded_.load()) {
        zero_commanded_.store(false);
        stall_detect_counter_ = 0;
        zero_start_time_ = get_node()->now();
    }

    // 继续发送置零力矩命令
    motor_command_effort_ = params_.zero_effort;

    // 检查是否超时
    if ((get_node()->now() - zero_start_time_).seconds() > params_.zero_timeout) {
        RCLCPP_WARN(get_node()->get_logger(), "Zero procedure timeout, marking as failed");
        zero_state_ = ZERO_STATE::ZERO_FAIL;
        return;
    }

    // 检查电机是否失能（力矩反馈过低）
    if (std::abs(motor_effort_) < params_.zero_effort_min) {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 500,
                        "Low motor effort detected: %.3f < %.3f",
                        std::abs(motor_effort_), params_.zero_effort_min);

        return;
    }

    // 检测堵转
    double position_change = std::abs(motor_expand_position_ - last_motor_expand_position_);
    last_motor_expand_position_ = motor_expand_position_;

    if (position_change < params_.zero_position_tolerance) {
        // 位置几乎没有变化，堵转计数器增加
        stall_detect_counter_++;

        // 输出置零进度
        RCLCPP_INFO_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                        "Zeroing in progress... stall detect count: %d/%ld",
                        stall_detect_counter_, params_.stall_detect_frames);

        if (stall_detect_counter_ >= params_.stall_detect_frames) {
            // 堵转检测成功
            RCLCPP_INFO(get_node()->get_logger(), "Motor stalled detected, zero procedure completed");
            circle_counter_->reset(motor_position_);
            motor_expand_position_ = 0.0;
            last_motor_expand_position_ = 0.0;
            stall_detect_counter_ = 0;
            zero_state_ = ZERO_STATE::ZERO_OK;
            return;
        }
    } else {
        // 位置有变化，重置堵转计数器
        stall_detect_counter_ = 0;
    }

}

void RMLeadScrewGripperController::process_zero_ok_() {
    // 置零成功后，根据夹爪状态机执行控制
    
    GRIPPER_STATE current_state = gripper_state_.load();
    
    switch (current_state) {
        case GRIPPER_STATE::OPENING:
            process_gripper_opening_();
            break;
            
        case GRIPPER_STATE::CLOSING:
            process_gripper_closing_();
            break;
            
        case GRIPPER_STATE::HOLDING:
            process_gripper_holding_();
            break;
            
        case GRIPPER_STATE::IDLE:
        default:
            process_gripper_idle_();
            break;
    }
    
    // 限幅
    motor_command_effort_ = std::clamp(motor_command_effort_, -params_.max_effort, params_.max_effort);
}

void RMLeadScrewGripperController::process_gripper_opening_() {
    // 张开模式：输出张开力矩并检测堵转（与夹紧逻辑一致）

    // 如果本轮已经完成张开，则直接返回
    if(open_stall_counter_ >= params_.stall_detect_frames){
        motor_command_effort_ = 0.0;
        return;
    }
    motor_command_effort_ = params_.open_effort;

    // 计算位置变化
    double position_change = std::abs(gripper_position_ - last_gripper_position_);

    if (position_change < params_.stall_position_tolerance) {
        // 位置稳定，计数器增加
        open_stall_counter_++;

        RCLCPP_INFO_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                            "Opening... stall count: %d/%ld",
                            open_stall_counter_, params_.stall_detect_frames);

        if (open_stall_counter_ >= params_.stall_detect_frames) {
            RCLCPP_INFO(get_node()->get_logger(), "Gripper opened successfully, entering IDLE");
            motor_command_effort_ = 0.0;
        }
    } else {
        // 位置有变化，重置计数器
        open_stall_counter_ = 0;
    }
}

void RMLeadScrewGripperController::process_gripper_closing_() {
    // 夹紧模式：输出夹紧力矩并检测堵转
    motor_command_effort_ = params_.close_effort;
    
    // 计算位置变化
    double position_change = std::abs(gripper_position_ - last_gripper_position_);
    
    if (position_change < params_.stall_position_tolerance) {
        // 位置稳定，计数器增加
        close_stall_counter_++;
        
        RCLCPP_INFO_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                            "Closing... stall count: %d/%ld",
                            close_stall_counter_, params_.stall_detect_frames);
        
        if (close_stall_counter_ >= params_.stall_detect_frames) {
            // 夹紧完成，转到 HOLDING 状态
            RCLCPP_INFO(get_node()->get_logger(), "Gripper closed successfully, entering HOLDING");
            gripper_state_.store(GRIPPER_STATE::HOLDING);
            close_stall_counter_ = 0;
        }
    } else {
        // 位置有变化，重置计数器
        close_stall_counter_ = 0;
    }
}

void RMLeadScrewGripperController::process_gripper_holding_() {
    // 保持夹紧：输出保持力矩
    motor_command_effort_ = params_.hold_effort;
    
    RCLCPP_DEBUG_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 5000,
                         "Holding with effort: %.3f", params_.hold_effort);
}

void RMLeadScrewGripperController::process_gripper_idle_() {
    // 空闲模式：读取外部力矩命令
    auto cmd = effort_command_buffer_.readFromRT();
    if (!watch_dog_->is_triggered() && cmd) {
        motor_command_effort_ = *cmd;
        watch_dog_->set_used();
    } else {
        // 无命令且看门狗超时，输出零力矩
        motor_command_effort_ = 0.0;
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                        "No effort command received and watchdog triggered, setting motor command to 0.0");
    }
    // 否则保持上一次的命令值
}

void RMLeadScrewGripperController::process_zero_fail_() {
    // 置零失败，输出 0 力矩
    motor_command_effort_ = 0.0;
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                        "Zero state failed, motor command set to 0.0");

}

void RMLeadScrewGripperController::process_zero_force_() {
    RCLCPP_INFO_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                        "Zero force completed, circle counter reset");

    zero_state_ = ZERO_STATE::ZERO_OK;
    
    circle_counter_->reset(motor_position_);
    motor_command_effort_ = 0.0;
    motor_expand_position_ = 0.0;
    last_motor_expand_position_ = 0.0;
    stall_detect_counter_ = 0;

}

void RMLeadScrewGripperController::publish_debug_info_() {
    try {
        // 发布电机位置
        if (debug_motor_position_publisher_->trylock()) {
            debug_motor_position_publisher_->msg_.data = motor_position_;
            debug_motor_position_publisher_->unlockAndPublish();
        }

        // 发布电机速度
        if (debug_motor_velocity_publisher_->trylock()) {
            debug_motor_velocity_publisher_->msg_.data = motor_velocity_;
            debug_motor_velocity_publisher_->unlockAndPublish();
        }

        // 发布电机力矩
        if (debug_motor_effort_publisher_->trylock()) {
            debug_motor_effort_publisher_->msg_.data = motor_effort_;
            debug_motor_effort_publisher_->unlockAndPublish();
        }

        // 发布夹爪位置
        if (debug_gripper_position_publisher_->trylock()) {
            debug_gripper_position_publisher_->msg_.data = gripper_position_;
            debug_gripper_position_publisher_->unlockAndPublish();
        }

        // 发布夹爪速度
        if (debug_gripper_velocity_publisher_->trylock()) {
            debug_gripper_velocity_publisher_->msg_.data = gripper_velocity_;
            debug_gripper_velocity_publisher_->unlockAndPublish();
        }

        // 发布夹爪力矩
        if (debug_gripper_effort_publisher_->trylock()) {
            debug_gripper_effort_publisher_->msg_.data = gripper_effort_;
            debug_gripper_effort_publisher_->unlockAndPublish();
        }

        // 发布电机命令
        if (debug_motor_command_publisher_->trylock()) {
            debug_motor_command_publisher_->msg_.data = motor_command_effort_;
            debug_motor_command_publisher_->unlockAndPublish();
        }

        // 发布命令（从缓冲区读取）
        auto cmd = effort_command_buffer_.readFromRT();
        if (cmd && debug_command_publisher_->trylock()) {
            debug_command_publisher_->msg_.data = *cmd;
            debug_command_publisher_->unlockAndPublish();
        }
    } catch (const std::exception & e) {
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                            "Exception during publishing debug info: %s", e.what());
    }
}

}  // namespace RM_hardware_interface
