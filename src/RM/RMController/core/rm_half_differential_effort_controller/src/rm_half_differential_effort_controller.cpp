#include "rm_half_differential_effort_controller/rm_half_differential_effort_controller.hpp"

#include <algorithm>

namespace RM_hardware_interface {

namespace {

bool has_subscribers(const rclcpp::PublisherBase::SharedPtr & publisher) {
    return publisher &&
           (publisher->get_subscription_count() + publisher->get_intra_process_subscription_count()) > 0U;
}

}  // namespace

void RMHalfDifferentialEffortController::refresh_subscription_caches_() {
    zero_state_has_subscribers_cache_.store(has_subscribers(zero_state_raw_pub_), std::memory_order_relaxed);
}

void RMHalfDifferentialEffortController::reset_velocity_filters_() {
    roll_motor_state_velocity_ = 0.0;
    pitch_motor_state_velocity_ = 0.0;
    roll_state_velocity_ = 0.0;
    pitch_state_velocity_ = 0.0;
    roll_motor_state_velocity_filter_initialized_ = false;
    pitch_motor_state_velocity_filter_initialized_ = false;
}

double RMHalfDifferentialEffortController::low_pass_filter_velocity_(
    double input, double coefficient, double & filtered_state, bool & initialized) const {
    if (!initialized) {
        filtered_state = input;
        initialized = true;
        return filtered_state;
    }

    filtered_state = coefficient * input + (1.0 - coefficient) * filtered_state;
    return filtered_state;
}

void RMHalfDifferentialEffortController::enter_post_zero_hold_() {
    roll_command_effort_ = 0.0;
    pitch_command_effort_ = 0.0;
    roll_motor_command_effort_ = 0.0;
    pitch_motor_command_effort_ = 0.0;

    if (!watchdog_) {
        return;
    }

    if (chainable_) {
        wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
        if (reference_interfaces_.size() >= 2) {
            reference_interfaces_[EXPORT_ROLL_COMMAND_EFFORT_INDEX_] = 0.0;
            reference_interfaces_[EXPORT_PITCH_COMMAND_EFFORT_INDEX_] = 0.0;
        }
    } else {
        command_buffer_.writeFromNonRT(rm_controller_interface::msg::EndDifferentialEffortCommand());
        command_received_.store(false, std::memory_order_relaxed);
        wait_for_fresh_command_after_zero_.store(true, std::memory_order_relaxed);
    }

    watchdog_->reset();
}

void RMHalfDifferentialEffortController::apply_motor_command_saturation_() {
    if (max_roll_motor_effort_command_ > 0.0) {
        roll_motor_command_effort_ = std::clamp(roll_motor_command_effort_, 
            -max_roll_motor_effort_command_, max_roll_motor_effort_command_);
    }
    if (max_pitch_motor_effort_command_ > 0.0) {
        pitch_motor_command_effort_ = std::clamp(pitch_motor_command_effort_, 
            -max_pitch_motor_effort_command_, max_pitch_motor_effort_command_);
    }
}

bool RMHalfDifferentialEffortController::update_motor_states_() {
    auto roll_position_opt = state_interfaces_[READ_ROLL_MOTOR_POSITION_INDEX_].get_optional(RT_INTERFACE_MAX_TRIES);
    auto pitch_position_opt = state_interfaces_[READ_PITCH_MOTOR_POSITION_INDEX_].get_optional(RT_INTERFACE_MAX_TRIES);
    auto roll_velocity_opt = state_interfaces_[READ_ROLL_MOTOR_VELOCITY_INDEX_].get_optional(RT_INTERFACE_MAX_TRIES);
    auto pitch_velocity_opt = state_interfaces_[READ_PITCH_MOTOR_VELOCITY_INDEX_].get_optional(RT_INTERFACE_MAX_TRIES);
    auto roll_effort_opt = state_interfaces_[READ_ROLL_MOTOR_EFFORT_INDEX_].get_optional(RT_INTERFACE_MAX_TRIES);
    auto pitch_effort_opt = state_interfaces_[READ_PITCH_MOTOR_EFFORT_INDEX_].get_optional(RT_INTERFACE_MAX_TRIES);

    if (!roll_position_opt.has_value() || !pitch_position_opt.has_value() ||
        !roll_velocity_opt.has_value() || !pitch_velocity_opt.has_value() ||
        !roll_effort_opt.has_value() || !pitch_effort_opt.has_value()) {
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 1000,
            "RMHalfDifferentialEffortController: failed to get motor states from state interfaces");
        return false;
    }

    roll_motor_state_position_ = roll_position_opt.value();
    pitch_motor_state_position_ = pitch_position_opt.value();
    roll_motor_expand_position_ = roll_motor_circle_counter_->update(roll_motor_state_position_);
    pitch_motor_expand_position_ = pitch_motor_circle_counter_->update(pitch_motor_state_position_);
    roll_motor_state_velocity_ = low_pass_filter_velocity_(
        roll_velocity_opt.value(),
        roll_motor_state_velocity_low_pass_coefficient_,
        roll_motor_state_velocity_,
        roll_motor_state_velocity_filter_initialized_);
    pitch_motor_state_velocity_ = low_pass_filter_velocity_(
        pitch_velocity_opt.value(),
        pitch_motor_state_velocity_low_pass_coefficient_,
        pitch_motor_state_velocity_,
        pitch_motor_state_velocity_filter_initialized_);
    roll_motor_state_effort_ = roll_effort_opt.value();
    pitch_motor_state_effort_ = pitch_effort_opt.value();

    if (!std::isfinite(roll_motor_expand_position_) ||
        !std::isfinite(pitch_motor_expand_position_) ||
        !std::isfinite(roll_motor_state_velocity_) ||
        !std::isfinite(pitch_motor_state_velocity_) ||
        !std::isfinite(roll_motor_state_effort_) ||
        !std::isfinite(pitch_motor_state_effort_)) {
        RCLCPP_ERROR_THROTTLE(
            this->get_node()->get_logger(),
            *this->get_node()->get_clock(),
            1000,
            "RMHalfDifferentialEffortController: non-finite motor state detected");
        return false;
    }

    roll_command_effort_ = 0.0;
    pitch_command_effort_ = 0.0;

    if (!chainable_) {
        if (wait_for_fresh_command_after_zero_.load(std::memory_order_relaxed) &&
            !command_received_.load(std::memory_order_relaxed)) {
            watchdog_->reset();
        } else {
            wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
            if (command_received_.load(std::memory_order_relaxed)) {
                auto command_p = command_buffer_.readFromRT();
                if (command_p) {
                    roll_command_effort_ = command_p->roll_effort;
                    pitch_command_effort_ = command_p->pitch_effort;
                }
                watchdog_->set_used();
                if (watchdog_->is_triggered()) {
                    RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 1000,
                        "RMHalfDifferentialEffortController: command watchdog triggered, setting command to zero");
                    roll_command_effort_ = 0.0;
                    pitch_command_effort_ = 0.0;
                }
            } else {
                watchdog_->reset();
            }
        }
    } else {
        roll_command_effort_ = reference_interfaces_[EXPORT_ROLL_COMMAND_EFFORT_INDEX_];
        pitch_command_effort_ = reference_interfaces_[EXPORT_PITCH_COMMAND_EFFORT_INDEX_];
    }

    if (!std::isfinite(roll_command_effort_) || !std::isfinite(pitch_command_effort_)) {
        RCLCPP_ERROR_THROTTLE(
            this->get_node()->get_logger(),
            *this->get_node()->get_clock(),
            1000,
            "RMHalfDifferentialEffortController: non-finite command effort detected");
        return false;
    }

    // Calculate joint states from motor states using the formulas from Readme.md
    // Position:
    // p_pitch = p_init_pitch + Δp_pitch_motor / k_pitch
    // p_roll = p_init_roll + (Δp_roll_motor - Δp_pitch_motor * k_pitch_roll_radius) / k_roll
    pitch_state_position_ = zero_pitch_position_ +
        pitch_motor_expand_position_ * (inverse_pitch_ ? -1.0 : 1.0) / k_pitch_;
    roll_state_position_ = zero_roll_position_ +
        (roll_motor_expand_position_ - pitch_motor_expand_position_ * k_pitch_roll_radius_) /
            k_roll_ * (inverse_roll_ ? -1.0 : 1.0);

    // Velocity:
    // v_pitch = v_pitch_motor / k_pitch
    // v_roll = (v_roll_motor - v_pitch_motor * k_pitch_roll_radius) / k_roll
    pitch_state_velocity_ = pitch_motor_state_velocity_ * (inverse_pitch_ ? -1.0 : 1.0) / k_pitch_;
    roll_state_velocity_ =
        (roll_motor_state_velocity_ - pitch_motor_state_velocity_ * k_pitch_roll_radius_) /
            k_roll_ * (inverse_roll_ ? -1.0 : 1.0);

    // Effort (from motor effort to joint effort):
    // e_roll = e_roll_motor * k_roll
    // e_pitch = e_pitch_motor * k_pitch + e_roll_motor * k_pitch_roll_radius
    roll_state_effort_ = roll_motor_state_effort_ * k_roll_ * (inverse_roll_ ? -1.0 : 1.0) * roll_joint_torque_transfer_coefficient_;
    pitch_state_effort_ = (pitch_motor_state_effort_ * k_pitch_ + roll_motor_state_effort_ * k_pitch_roll_radius_) *
        (inverse_pitch_ ? -1.0 : 1.0) * pitch_joint_torque_transfer_coefficient_;

    // Calculate motor commands from joint commands
    // e_roll_motor = e_roll / k_roll
    // e_pitch_motor = e_pitch / k_pitch - e_roll * k_pitch_roll_radius / (k_pitch * k_roll)
    roll_motor_command_effort_ =
        roll_command_effort_ / roll_joint_torque_transfer_coefficient_ / k_roll_ * (inverse_roll_ ? -1.0 : 1.0);
    pitch_motor_command_effort_ =
        (pitch_command_effort_ * (inverse_pitch_ ? -1.0 : 1.0) / pitch_joint_torque_transfer_coefficient_ / k_pitch_ -
         roll_command_effort_ * (inverse_roll_ ? -1.0 : 1.0) / roll_joint_torque_transfer_coefficient_ * k_pitch_roll_radius_ / (k_pitch_ * k_roll_));

    if (!std::isfinite(roll_motor_command_effort_) || !std::isfinite(pitch_motor_command_effort_)) {
        RCLCPP_ERROR_THROTTLE(
            this->get_node()->get_logger(),
            *this->get_node()->get_clock(),
            1000,
            "RMHalfDifferentialEffortController: non-finite motor command generated");
        return false;
    }
    apply_motor_command_saturation_();

    // Write export state
    state_interfaces_values_[EXPORT_ROLL_STATE_POSITION_INDEX_] = roll_state_position_;
    state_interfaces_values_[EXPORT_PITCH_STATE_POSITION_INDEX_] = pitch_state_position_;
    state_interfaces_values_[EXPORT_ROLL_STATE_VELOCITY_INDEX_] = roll_state_velocity_;
    state_interfaces_values_[EXPORT_PITCH_STATE_VELOCITY_INDEX_] = pitch_state_velocity_;
    state_interfaces_values_[EXPORT_ROLL_STATE_EFFORT_INDEX_] = roll_state_effort_;
    state_interfaces_values_[EXPORT_PITCH_STATE_EFFORT_INDEX_] = pitch_state_effort_;

    return true;
}

void RMHalfDifferentialEffortController::publish_debug_info_() {
    if (debug_roll_motor_state_position_pub_ && debug_roll_motor_state_position_pub_->trylock()) {
        debug_roll_motor_state_position_pub_->msg_.data = static_cast<float>(roll_motor_state_position_);
        debug_roll_motor_state_position_pub_->unlockAndPublish();
    }
    if (debug_roll_motor_state_velocity_pub_ && debug_roll_motor_state_velocity_pub_->trylock()) {
        debug_roll_motor_state_velocity_pub_->msg_.data = static_cast<float>(roll_motor_state_velocity_);
        debug_roll_motor_state_velocity_pub_->unlockAndPublish();
    }
    if (debug_roll_motor_state_effort_pub_ && debug_roll_motor_state_effort_pub_->trylock()) {
        debug_roll_motor_state_effort_pub_->msg_.data = static_cast<float>(roll_motor_state_effort_);
        debug_roll_motor_state_effort_pub_->unlockAndPublish();
    }
    if (debug_pitch_motor_state_position_pub_ && debug_pitch_motor_state_position_pub_->trylock()) {
        debug_pitch_motor_state_position_pub_->msg_.data = static_cast<float>(pitch_motor_state_position_);
        debug_pitch_motor_state_position_pub_->unlockAndPublish();
    }
    if (debug_pitch_motor_state_velocity_pub_ && debug_pitch_motor_state_velocity_pub_->trylock()) {
        debug_pitch_motor_state_velocity_pub_->msg_.data = static_cast<float>(pitch_motor_state_velocity_);
        debug_pitch_motor_state_velocity_pub_->unlockAndPublish();
    }
    if (debug_pitch_motor_state_effort_pub_ && debug_pitch_motor_state_effort_pub_->trylock()) {
        debug_pitch_motor_state_effort_pub_->msg_.data = static_cast<float>(pitch_motor_state_effort_);
        debug_pitch_motor_state_effort_pub_->unlockAndPublish();
    }

    if (debug_roll_motor_expand_position_pub_ && debug_roll_motor_expand_position_pub_->trylock()) {
        debug_roll_motor_expand_position_pub_->msg_.data = static_cast<float>(roll_motor_expand_position_);
        debug_roll_motor_expand_position_pub_->unlockAndPublish();
    }
    if (debug_pitch_motor_expand_position_pub_ && debug_pitch_motor_expand_position_pub_->trylock()) {
        debug_pitch_motor_expand_position_pub_->msg_.data = static_cast<float>(pitch_motor_expand_position_);
        debug_pitch_motor_expand_position_pub_->unlockAndPublish();
    }

    if (debug_roll_motor_command_effort_pub_ && debug_roll_motor_command_effort_pub_->trylock()) {
        debug_roll_motor_command_effort_pub_->msg_.data = static_cast<float>(roll_motor_command_effort_);
        debug_roll_motor_command_effort_pub_->unlockAndPublish();
    }
    if (debug_pitch_motor_command_effort_pub_ && debug_pitch_motor_command_effort_pub_->trylock()) {
        debug_pitch_motor_command_effort_pub_->msg_.data = static_cast<float>(pitch_motor_command_effort_);
        debug_pitch_motor_command_effort_pub_->unlockAndPublish();
    }

    if (debug_roll_joint_state_position_pub_ && debug_roll_joint_state_position_pub_->trylock()) {
        debug_roll_joint_state_position_pub_->msg_.data = static_cast<float>(roll_state_position_);
        debug_roll_joint_state_position_pub_->unlockAndPublish();
    }
    if (debug_roll_joint_state_velocity_pub_ && debug_roll_joint_state_velocity_pub_->trylock()) {
        debug_roll_joint_state_velocity_pub_->msg_.data = static_cast<float>(roll_state_velocity_);
        debug_roll_joint_state_velocity_pub_->unlockAndPublish();
    }
    if (debug_roll_joint_state_effort_pub_ && debug_roll_joint_state_effort_pub_->trylock()) {
        debug_roll_joint_state_effort_pub_->msg_.data = static_cast<float>(roll_state_effort_);
        debug_roll_joint_state_effort_pub_->unlockAndPublish();
    }
    if (debug_pitch_joint_state_position_pub_ && debug_pitch_joint_state_position_pub_->trylock()) {
        debug_pitch_joint_state_position_pub_->msg_.data = static_cast<float>(pitch_state_position_);
        debug_pitch_joint_state_position_pub_->unlockAndPublish();
    }
    if (debug_pitch_joint_state_velocity_pub_ && debug_pitch_joint_state_velocity_pub_->trylock()) {
        debug_pitch_joint_state_velocity_pub_->msg_.data = static_cast<float>(pitch_state_velocity_);
        debug_pitch_joint_state_velocity_pub_->unlockAndPublish();
    }
    if (debug_pitch_joint_state_effort_pub_ && debug_pitch_joint_state_effort_pub_->trylock()) {
        debug_pitch_joint_state_effort_pub_->msg_.data = static_cast<float>(pitch_state_effort_);
        debug_pitch_joint_state_effort_pub_->unlockAndPublish();
    }

    if (debug_roll_joint_command_effort_pub_ && debug_roll_joint_command_effort_pub_->trylock()) {
        debug_roll_joint_command_effort_pub_->msg_.data = static_cast<float>(roll_command_effort_);
        debug_roll_joint_command_effort_pub_->unlockAndPublish();
    }
    if (debug_pitch_joint_command_effort_pub_ && debug_pitch_joint_command_effort_pub_->trylock()) {
        debug_pitch_joint_command_effort_pub_->msg_.data = static_cast<float>(pitch_command_effort_);
        debug_pitch_joint_command_effort_pub_->unlockAndPublish();
    }
}

controller_interface::return_type RMHalfDifferentialEffortController::update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    static rclcpp::Time last_time;

    auto state = zero_state_.load();

    if (!update_motor_states_()) {
        // Set all commands to zero on read error
        roll_motor_command_effort_ = 0.0;
        pitch_motor_command_effort_ = 0.0;
        if (!command_interfaces_[WRITE_ROLL_MOTOR_EFFORT_INDEX_].set_value(0.0, RT_INTERFACE_MAX_TRIES)) {
            RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMHalfDifferentialEffortController: failed to set roll effort to 0.0 on read error!");
        }
        if (!command_interfaces_[WRITE_PITCH_MOTOR_EFFORT_INDEX_].set_value(0.0, RT_INTERFACE_MAX_TRIES)) {
            RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                "RMHalfDifferentialEffortController: failed to set pitch effort to 0.0 on read error!");
        }
    }

    controller_interface::return_type ret;

    switch (state) {
        case ZERO_STATE::ZERO_INPROGRESS:
            ret = process_zero_(time, period);
            break;
        case ZERO_STATE::ZERO_OK:
            ret = process_command_(time, period);
            break;
        case ZERO_STATE::ZERO_FAIL:
        default:
            ret = process_zero_failure_(time, period);
            break;
    }

    if (debug_mode_) {
        publish_debug_info_();

        auto dt = (get_node()->now() - time).seconds();
        if (debug_time_loop_pub_ && debug_time_loop_pub_->trylock()) {
            debug_time_loop_pub_->msg_.data = static_cast<float>(dt);
            debug_time_loop_pub_->unlockAndPublish();
        }
        if (last_time.get_clock_type() == time.get_clock_type() && debug_callinterval_pub_ && debug_callinterval_pub_->trylock()) {
            debug_callinterval_pub_->msg_.data = static_cast<float>((time - last_time).seconds());
            debug_callinterval_pub_->unlockAndPublish();
        }
        last_time = time;
    }

    // Publish zero state
    state = zero_state_.load();
    if (zero_state_pub_ && zero_state_has_subscribers_cache_.load(std::memory_order_relaxed) &&
        zero_state_pub_->trylock()) {
        zero_state_pub_->msg_.data = static_cast<int8_t>(state);
        zero_state_pub_->unlockAndPublish();
    }

    return ret;
}

controller_interface::return_type RMHalfDifferentialEffortController::process_zero_(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    (void)period;

    std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
    if ((time - zero_start_time_).seconds() > params_.zero_timeout) {
        RCLCPP_ERROR(this->get_node()->get_logger(), "RMHalfDifferentialEffortController: zero timeout reached, setting ZERO_FAIL state.");
        zero_state_.store(ZERO_STATE::ZERO_FAIL);
        return controller_interface::return_type::OK;
    }

    // Check if motors are enabled
    bool roll_enabled = true;
    bool pitch_enabled = true;

    if (zero_enable_check_enabled_) {
        if (zero_roll_motor_enable_effort_threshold_ > 0.0) {
            roll_enabled = std::abs(roll_motor_state_effort_) >= zero_roll_motor_enable_effort_threshold_;
        }
        if (zero_pitch_motor_enable_effort_threshold_ > 0.0) {
            pitch_enabled = std::abs(pitch_motor_state_effort_) >= zero_pitch_motor_enable_effort_threshold_;
        }
    }

    if (!roll_enabled || !pitch_enabled) {
        RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 1000,
            "RMHalfDifferentialEffortController: motor not enabled, waiting... roll_effort=%.3f (threshold=%.3f, enabled=%s), pitch_effort=%.3f (threshold=%.3f, enabled=%s)",
            roll_motor_state_effort_, zero_roll_motor_enable_effort_threshold_, roll_enabled ? "YES" : "NO",
            pitch_motor_state_effort_, zero_pitch_motor_enable_effort_threshold_, pitch_enabled ? "YES" : "NO");
        zero_reach_limit_attempts_ = 0;
        previous_zero_roll_motor_position_ = roll_motor_state_position_;
        previous_zero_pitch_motor_position_ = pitch_motor_state_position_;
    } else {
        auto check_stable = [&](double previous_position, double current_position) {
            double delta = std::abs(current_position - previous_position);
            if (delta > params_.maximum_rotational_range / 2.0) {
                delta = params_.maximum_rotational_range - delta;
            }
            return delta < params_.zero_position_tolerance;
        };

        bool roll_stable = check_stable(previous_zero_roll_motor_position_, roll_motor_state_position_);
        bool pitch_stable = check_stable(previous_zero_pitch_motor_position_, pitch_motor_state_position_);
        bool roll_effort_ok = std::abs(roll_motor_state_effort_ - zero_effort_roll_motor_) < params_.zero_effort_threshold;
        bool pitch_effort_ok = std::abs(pitch_motor_state_effort_ - zero_effort_pitch_motor_) < params_.zero_effort_threshold;

        if (roll_stable && pitch_stable && roll_effort_ok && pitch_effort_ok) {
            zero_reach_limit_attempts_++;
            if (params_.zero_stable_count < 10 || zero_reach_limit_attempts_ % (params_.zero_stable_count / 10) == 0) {
                RCLCPP_INFO(this->get_node()->get_logger(), "RMHalfDifferentialEffortController: zero in progress, stable detected %d/%ld", zero_reach_limit_attempts_, params_.zero_stable_count);
            }
        } else {
            zero_reach_limit_attempts_ = 0;

            if (!roll_stable) {
                RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                    "RMHalfDifferentialEffortController: zero in progress but count stop, roll motor position not stable enough.");
            }
            if (!pitch_stable) {
                RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                    "RMHalfDifferentialEffortController: zero in progress but count stop, pitch motor position not stable enough.");
            }
            if (!roll_effort_ok) {
                RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                    "RMHalfDifferentialEffortController: zero in progress but count stop, roll motor effort not close to zero_effort_roll_motor.");
            }
            if (!pitch_effort_ok) {
                RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
                    "RMHalfDifferentialEffortController: zero in progress but count stop, pitch motor effort not close to zero_effort_pitch_motor.");
            }
        }
        previous_zero_roll_motor_position_ = roll_motor_state_position_;
        previous_zero_pitch_motor_position_ = pitch_motor_state_position_;
    }

    if (zero_reach_limit_attempts_ >= params_.zero_stable_count) {
        bool reset_success = true;
        try {
            roll_motor_circle_counter_->reset(roll_motor_state_position_);
            pitch_motor_circle_counter_->reset(pitch_motor_state_position_);

            roll_state_position_ = zero_roll_position_;
            pitch_state_position_ = zero_pitch_position_;
        } catch (const std::exception & e) {
            RCLCPP_ERROR(this->get_node()->get_logger(), "RMHalfDifferentialEffortController: zero reset error: %s", e.what());
            zero_state_.store(ZERO_STATE::ZERO_FAIL);
            reset_success = false;
        }

        if (reset_success) {
            enter_post_zero_hold_();
            RCLCPP_INFO(this->get_node()->get_logger(), "RMHalfDifferentialEffortController: zero completed successfully.");
            zero_state_.store(ZERO_STATE::ZERO_OK);
        }
    }

    if (!command_interfaces_[WRITE_ROLL_MOTOR_EFFORT_INDEX_].set_value(
            zero_effort_roll_motor_, RT_INTERFACE_MAX_TRIES)) {
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMHalfDifferentialEffortController: zero in progress failed to set roll effort to zero_effort!");
    }
    if (!command_interfaces_[WRITE_PITCH_MOTOR_EFFORT_INDEX_].set_value(
            zero_effort_pitch_motor_, RT_INTERFACE_MAX_TRIES)) {
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMHalfDifferentialEffortController: zero in progress failed to set pitch effort to zero_effort!");
    }

    roll_motor_command_effort_ = zero_effort_roll_motor_;
    pitch_motor_command_effort_ = zero_effort_pitch_motor_;

    return controller_interface::return_type::OK;
}

controller_interface::return_type RMHalfDifferentialEffortController::process_command_(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    (void)time;
    (void)period;

    if (!command_interfaces_[WRITE_ROLL_MOTOR_EFFORT_INDEX_].set_value(
            roll_motor_command_effort_, RT_INTERFACE_MAX_TRIES)) {
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMHalfDifferentialEffortController: failed to set roll effort command!");
    }
    if (!command_interfaces_[WRITE_PITCH_MOTOR_EFFORT_INDEX_].set_value(
            pitch_motor_command_effort_, RT_INTERFACE_MAX_TRIES)) {
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMHalfDifferentialEffortController: failed to set pitch effort command!");
    }
    return controller_interface::return_type::OK;
}

controller_interface::return_type RMHalfDifferentialEffortController::process_zero_failure_(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    (void)time;
    (void)period;

    RCLCPP_WARN_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 1000,
        "RMHalfDifferentialEffortController: in ZERO_FAIL state, commands set to zero.");

    if (!command_interfaces_[WRITE_ROLL_MOTOR_EFFORT_INDEX_].set_value(0.0, RT_INTERFACE_MAX_TRIES)) {
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMHalfDifferentialEffortController: zero fail failed to set roll effort to zero!");
    }
    if (!command_interfaces_[WRITE_PITCH_MOTOR_EFFORT_INDEX_].set_value(0.0, RT_INTERFACE_MAX_TRIES)) {
        RCLCPP_ERROR_THROTTLE(this->get_node()->get_logger(), *this->get_node()->get_clock(), 500,
            "RMHalfDifferentialEffortController: zero fail failed to set pitch effort to zero!");
    }

    roll_motor_command_effort_ = 0.0;
    pitch_motor_command_effort_ = 0.0;

    return controller_interface::return_type::OK;
}

} // namespace RM_hardware_interface
