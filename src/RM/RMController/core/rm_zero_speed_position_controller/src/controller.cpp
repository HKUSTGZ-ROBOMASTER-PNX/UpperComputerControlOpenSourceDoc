#include "rm_zero_speed_position_controller/rm_zero_speed_position_controller.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

#include <cmath>

namespace RM_hardware_interface {

bool RMZeroSpeedPositionController::update_states_() {
    // Read state interfaces by index
    // state_interfaces_[SPEED_STATE_INDEX] = {motor_name}/velocity
    // state_interfaces_[POSITION_STATE_INDEX] = {motor_name}/position
    // state_interfaces_[EFFORT_STATE_INDEX] = {motor_name}/effort
    if (state_interfaces_.size() < 3) {
        return false;
    }

    auto speed_opt = state_interfaces_[SPEED_STATE_INDEX].get_optional();
    auto pos_opt = state_interfaces_[POSITION_STATE_INDEX].get_optional();
    auto eff_opt = state_interfaces_[EFFORT_STATE_INDEX].get_optional();
    if (!speed_opt.has_value() || !pos_opt.has_value() || !eff_opt.has_value()) {
        return false;
    }

    if (!std::isfinite(speed_opt.value()) ||
        !std::isfinite(pos_opt.value()) ||
        !std::isfinite(eff_opt.value())) {
        return false;
    }

    current_speed_ = speed_opt.value();
    current_motor_position_ = pos_opt.value();
    current_effort_ = eff_opt.value();

    current_position_ = circle_counter_->update(current_motor_position_) + params_.zero_position;
    if (!std::isfinite(current_position_)) {
        return false;
    }

    // Motor enable: |effort| >= threshold means motor is powered/enabled
    motor_enabled_ = (std::fabs(current_effort_) >= params_.motor_enable_effort_threshold);

    return true;
}

bool RMZeroSpeedPositionController::set_effort_command_(double effort, const char * failure_message) {
    if (command_interfaces_.size() <= static_cast<std::size_t>(EFFORT_COMMAND_INDEX)) {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 5000,
            "Effort command interface is not assigned");
        return false;
    }
    if (!command_interfaces_[EFFORT_COMMAND_INDEX].set_value(effort)) {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 5000,
            "%s", failure_message);
        return false;
    }
    return true;
}

controller_interface::return_type RMZeroSpeedPositionController::update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    // 1) Read states
    if (!update_states_()) {
        process_internal_read_error_(time, period);
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, 
            "Failed to read state interfaces. Skip this control cycle. ");
        return controller_interface::return_type::OK;
    }

    // zero_state_pub_ always publishes (not a debug topic)
    if (zero_state_pub_ && zero_state_pub_->trylock()) {
        zero_state_pub_->msg_.data = static_cast<int8_t>(zero_state_.load());
        zero_state_pub_->unlockAndPublish();
    }

    // 3) ZERO state machine switch
    switch (zero_state_.load(std::memory_order_relaxed)) {
        case ZERO_STATE::ZERO_INPROGRESS:
            process_zero_(time, period);
            return controller_interface::return_type::OK;
        case ZERO_STATE::ZERO_FORCE:
            process_force_zero_(time, period);
            return controller_interface::return_type::OK;
        case ZERO_STATE::ZERO_FAIL:
            process_zero_failure_(time, period);
            return controller_interface::return_type::OK;
        default:
            // ZERO_OK -> normal operation
            break;
    }

    // 4) NORMAL CONTROL (ZERO_OK)
    if (chainable_) {
        if (reference_interfaces_.size() >= 2) {
            speed_command_ = reference_interfaces_[CHAINED_SPEED_COMMAND_INDEX];
            position_command_ = reference_interfaces_[CHAINED_POSITION_COMMAND_INDEX];
        }
    } else {
        if (wait_for_fresh_command_after_zero_.load(std::memory_order_relaxed) &&
            !command_received_.load(std::memory_order_relaxed)) {
            watchdog_->reset();
            speed_command_ = 0.0;
            position_command_ = current_position_;
        } else if (command_received_.load(std::memory_order_relaxed)) {
            wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
            auto cmd = command_buffer_.readFromRT();
            if (cmd) {
                speed_command_ = cmd->speed;
                position_command_ = cmd->position;
            }
            if (reference_timeout_enabled_) {
                watchdog_->set_used();
            }
        } else {
            watchdog_->reset();
            speed_command_ = 0.0;
            position_command_ = current_position_;
        }

        if (reference_timeout_enabled_ && watchdog_->is_triggered()){
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Reference command timeout!");
            speed_command_ = 0.0;
            position_command_ = current_position_; // Hold position on timeout
        }
    }

    if (!std::isfinite(speed_command_) || !std::isfinite(position_command_)) {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "Non-finite reference command, holding current position");
        speed_command_ = 0.0;
        position_command_ = current_position_;
    }

    double eff = 0.0;
    // c) Position bounds
    double pos_min = params_.pos_min;
    double pos_max = params_.pos_max;
    position_command_ = std::clamp(position_command_, pos_min, pos_max);

    // d) Mode BRANCH
    double pos_output = 0.0;
    if (control_mode_ == ControlMode::POSITION_SPEED) {
        pos_output = position_pid_->calculate(current_position_, position_command_, period.seconds());
        pos_output = std::clamp(pos_output, -std::abs(speed_command_), std::abs(speed_command_));
        double speed_output = speed_pid_->calculate(current_speed_, pos_output, period.seconds());
        eff = speed_output;
    } else {
        // ONLY_SPEED
        eff = speed_pid_->calculate(current_speed_, speed_command_, period.seconds());
    }

    // e) Friction compensation
    eff += compute_friction_compensation(current_speed_);
    // f) Feedforward
    eff += params_.feedforward_torque;
    // g) Clamp
    eff = std::clamp(eff, -params_.vel_MaxOut, params_.vel_MaxOut);
    if (!std::isfinite(eff)) {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "Non-finite effort command generated, forcing zero effort");
        eff = 0.0;
    }

    if (debug_mode_) {

        auto publish_debug = [&](auto pub, double value) {
            if (pub && pub->trylock()) {
                pub->msg_.data = value;
                pub->unlockAndPublish();
            }
        };

        publish_debug(pos_pid_p_pub_, position_pid_->get_proportional());
        publish_debug(pos_pid_i_pub_, position_pid_->get_integral());
        publish_debug(pos_pid_d_pub_, position_pid_->get_derivative());
        publish_debug(pos_pid_output_pub_, position_pid_->get_output());
        publish_debug(vel_pid_p_pub_, speed_pid_->get_proportional());
        publish_debug(vel_pid_i_pub_, speed_pid_->get_integral());
        publish_debug(vel_pid_d_pub_, speed_pid_->get_derivative());
        publish_debug(vel_pid_output_pub_, speed_pid_->get_output());
        publish_debug(motor_position_pub_, current_position_);
        publish_debug(motor_velocity_pub_, current_speed_);
        publish_debug(motor_effort_pub_, current_effort_);
        publish_debug(ref_position_pub_, position_command_);
        publish_debug(ref_velocity_pub_, speed_command_);
        publish_debug(ref_effort_pub_, eff);
    }

    // h) WRITE command to EFFORT_COMMAND_INDEX
    set_effort_command_(eff, "Failed to set effort command");

    // i) Update exported state interfaces for downstream chainable controllers
    if (state_interfaces_values_.size() >= 3) {
        state_interfaces_values_[EXPORTED_STATE_POSITION_INDEX] = current_position_;
        state_interfaces_values_[EXPORTED_STATE_VELOCITY_INDEX] = current_speed_;
        state_interfaces_values_[EXPORTED_STATE_EFFORT_INDEX] = current_effort_;
    }

    // j) Persist previous reference
    previous_ref_position_ = position_command_;

    return controller_interface::return_type::OK;
}

controller_interface::return_type RMZeroSpeedPositionController::process_zero_(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    (void)period;
    // 1. Timeout check
    auto zero_start_time = rclcpp::Time(
        zero_start_time_ns_.load(std::memory_order_relaxed),
        time.get_clock_type());
    if ((time - zero_start_time).seconds() > params_.zero_timeout) {
        RCLCPP_WARN(get_node()->get_logger(),
            "Zero timeout after %.2f seconds", (time - zero_start_time).seconds());
        zero_state_.store(ZERO_STATE::ZERO_FAIL, std::memory_order_relaxed);
        return controller_interface::return_type::OK;
    }

    // 3. Stability checks
    double pos_delta = current_motor_position_ - previous_zero_motor_position_;
    while (pos_delta > max_journey_ / 2.0) pos_delta -= max_journey_;
    while (pos_delta < -max_journey_ / 2.0) pos_delta += max_journey_;
    bool speed_stable = std::fabs(current_speed_) < params_.zero_velocity_threshold;
    bool position_stable = std::fabs(pos_delta) < params_.zero_position_tolerance;

    if (!zero_position_sample_initialized_.exchange(true, std::memory_order_relaxed)) {
        previous_zero_motor_position_ = current_motor_position_;
        pos_delta = 0.0;
        position_stable = true;
    }

    if (motor_enabled_ && speed_stable && position_stable) {
        const auto attempts = zero_reach_limit_attempts_.fetch_add(1, std::memory_order_relaxed) + 1;
        if (attempts % 10 == 0) {
            RCLCPP_DEBUG(get_node()->get_logger(),
                "Zero progress: %d/%ld stable readings", attempts,
                params_.zero_stable_count);
        }
    } else {
        zero_reach_limit_attempts_.store(0, std::memory_order_relaxed);
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "Zero unstable: motor=%d speed=%.4f pos_delta=%.4f",
            motor_enabled_, current_speed_, pos_delta);
    }

    // 4. Update previous position
    previous_zero_motor_position_ = current_motor_position_;

    // 5. Check completion
    if (zero_reach_limit_attempts_.load(std::memory_order_relaxed) >= params_.zero_stable_count) {
        RCLCPP_INFO(get_node()->get_logger(), "Zero completed at position %.4f", current_motor_position_);
        circle_counter_->reset(current_motor_position_);
        enter_post_zero_hold_();
        zero_state_.store(ZERO_STATE::ZERO_OK, std::memory_order_relaxed);
    }

    // 6. Apply zero effort to drive motor toward mechanical stop
    set_effort_command_(params_.zero_effort, "Failed to set zero effort");

    return controller_interface::return_type::OK;
}

controller_interface::return_type RMZeroSpeedPositionController::process_force_zero_(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    (void)time;
    (void)period;
    circle_counter_->reset(current_motor_position_);
    enter_post_zero_hold_();
    zero_state_.store(ZERO_STATE::ZERO_OK, std::memory_order_relaxed);
    set_effort_command_(0.0, "Failed to set zero effort in force_zero");
    return controller_interface::return_type::OK;
}

controller_interface::return_type RMZeroSpeedPositionController::process_zero_failure_(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    (void)time;
    (void)period;
    set_effort_command_(0.0, "Failed to set zero effort on failure");
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "Zeroing failed, entering safe state");
    return controller_interface::return_type::OK;
}

controller_interface::return_type RMZeroSpeedPositionController::process_internal_read_error_(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    (void)time;
    (void)period;
    set_effort_command_(0.0, "Failed to set zero effort on read error");
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "Internal read error in RMZeroSpeedPositionController");
    return controller_interface::return_type::OK;
}

void RMZeroSpeedPositionController::enter_post_zero_hold_() {
    rm_controller_interface::msg::PositionSpeedCommand empty_cmd;
    empty_cmd.speed = 0.0;
    empty_cmd.position = params_.zero_position;
    command_buffer_.writeFromNonRT(empty_cmd);
    command_received_.store(false, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(true, std::memory_order_relaxed);
    watchdog_->reset();
    if (position_pid_) {
        position_pid_->reset();
    }
    if (speed_pid_) {
        speed_pid_->reset();
    }

    if (chainable_) {
        if (reference_interfaces_.size() >= 2) {
            reference_interfaces_[CHAINED_SPEED_COMMAND_INDEX] = 0.0;
            reference_interfaces_[CHAINED_POSITION_COMMAND_INDEX] = params_.zero_position;
        }
    }

    RCLCPP_INFO(get_node()->get_logger(), "Entering post-zero hold");
}

double RMZeroSpeedPositionController::compute_friction_compensation(double velocity) {
    if (std::fabs(velocity) < params_.friction_velocity_deadband) {
        return 0.0;
    }
    return params_.friction_coulomb * (velocity > 0.0 ? 1.0 : -1.0) +
           params_.friction_viscous * velocity;
}

} // namespace RM_hardware_interface
