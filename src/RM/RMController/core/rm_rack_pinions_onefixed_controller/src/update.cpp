#include "rm_rack_pinions_onefixed_controller/rm_rack_pinions_onefixed_controller.hpp"

#include <algorithm>
#include <cmath>

namespace RM_hardware_interface
{

    RMRackPinionsOnefixedController::UpdateCycleGuard::UpdateCycleGuard(
        RMRackPinionsOnefixedController &controller,
        bool &should_publish)
        : controller_(controller), should_publish_(should_publish)
    {
    }

    RMRackPinionsOnefixedController::UpdateCycleGuard::~UpdateCycleGuard()
    {
        controller_.finalize_cycle_command_();
        controller_.update_exported_state_interfaces_();
        controller_.write_motor_command_();
        controller_.publish_zero_state_topic_();
        if (should_publish_)
        {
            controller_.publish_state_topics_();
            controller_.publish_debug_topics_();
        }
    }

    void RMRackPinionsOnefixedController::start_zeroing_(const rclcpp::Time &time)
    {
        std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
        zero_start_time_ = time;
        zero_reach_limit_attempts_ = 0;
        previous_zero_motor_position_ = motor_state_position_;
        disable_detection_armed_ = false;
        disable_detect_counter_ = 0;
        motion_session_reset_requested_.store(false, std::memory_order_relaxed);
        reset_motion_timeout_state_();
        zero_state_.store(RackZeroState::ZEROING, std::memory_order_relaxed);
    }

    bool RMRackPinionsOnefixedController::update_motor_states_()
    {
        auto position = state_interfaces_[READ_MOTOR_POSITION_INDEX_].get_optional();
        auto velocity = state_interfaces_[READ_MOTOR_VELOCITY_INDEX_].get_optional();
        auto effort = state_interfaces_[READ_MOTOR_EFFORT_INDEX_].get_optional();

        if (!position.has_value() || !velocity.has_value() || !effort.has_value())
        {
            RCLCPP_ERROR_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "RMRackPinionsOnefixedController: failed to read motor state interfaces");
            return false;
        }

        try
        {
            motor_state_position_ = position.value();
            motor_state_velocity_ = velocity.value();
            motor_state_effort_ = effort.value();
            motor_state_expand_position_ = motor_circle_counter_->update(motor_state_position_);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "RMRackPinionsOnefixedController: failed to unwrap motor position: %s",
                e.what());
            return false;
        }

        if (!std::isfinite(motor_state_expand_position_) ||
            !std::isfinite(motor_state_velocity_) ||
            !std::isfinite(motor_state_effort_))
        {
            RCLCPP_ERROR_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "RMRackPinionsOnefixedController: non-finite motor state detected");
            return false;
        }

        motor_linear_position_ = pinion_radius_ * motor_state_expand_position_;
        pinion_state_position_ = zero_pinion_position_ + 2.0 * motor_linear_position_;
        pinion_state_velocity_ = 2.0 * pinion_radius_ * motor_state_velocity_;
        pinion_state_effort_ = motor_state_effort_ / (2.0 * pinion_radius_);

        return true;
    }

    void RMRackPinionsOnefixedController::update_exported_state_interfaces_()
    {
        if (zero_state_.load(std::memory_order_relaxed) == RackZeroState::ZEROED)
        {
            state_interfaces_values_[EXPORT_PINION_STATE_POSITION_INDEX_] = pinion_state_position_;
            state_interfaces_values_[EXPORT_PINION_STATE_VELOCITY_INDEX_] = pinion_state_velocity_;
            state_interfaces_values_[EXPORT_PINION_STATE_EFFORT_INDEX_] = pinion_state_effort_;
            return;
        }

        state_interfaces_values_[EXPORT_PINION_STATE_POSITION_INDEX_] = zero_pinion_position_;
        state_interfaces_values_[EXPORT_PINION_STATE_VELOCITY_INDEX_] = 0.0;
        state_interfaces_values_[EXPORT_PINION_STATE_EFFORT_INDEX_] = 0.0;
    }

    void RMRackPinionsOnefixedController::reset_pid_and_stage_state_()
    {
        velocity_pid_.reset();
        rise_frame_count_.store(0, std::memory_order_relaxed);
        down_block_counter_ = 0;
        current_down_stage_ = 0;
        current_target_pinion_velocity_ = 0.0;
        current_friction_ff_ = 0.0;
        current_friction_viscous_term_ = 0.0;
        current_friction_static_term_ = 0.0;
        current_gravity_ff_ = 0.0;
        current_support_ff_ = 0.0;
        current_pid_debug_ = VelocityPid::DebugState{};
    }

    void RMRackPinionsOnefixedController::reset_motion_timeout_state_()
    {
        rise_timeout_active_ = false;
        down_timeout_active_ = false;
    }

    bool RMRackPinionsOnefixedController::is_disable_detection_mode_(ControlMode control_mode) const
    {
        return control_mode == ControlMode::RISING_PID ||
               control_mode == ControlMode::DOWN_PID ||
               control_mode == ControlMode::DOWN_SUPPORT_PID ||
               control_mode == ControlMode::DOWN_SUPPORT_HOLD;
    }

    void RMRackPinionsOnefixedController::update_motion_timeout_state_(
        ControlMode control_mode,
        const rclcpp::Time & time)
    {
        if (motion_session_reset_requested_.exchange(false, std::memory_order_relaxed))
        {
            reset_motion_timeout_state_();
            if (control_mode == ControlMode::RISING_PID && rise_timeout_ > 0.0)
            {
                rise_start_time_ = time;
                rise_timeout_active_ = true;
            }
            if (control_mode == ControlMode::DOWN_PID && down_timeout_ > 0.0)
            {
                down_start_time_ = time;
                down_timeout_active_ = true;
            }
            disable_detection_armed_ = false;
            disable_detect_counter_ = 0;
        }

        if (control_mode != ControlMode::RISING_PID)
        {
            rise_timeout_active_ = false;
        }
        if (control_mode != ControlMode::DOWN_PID &&
            control_mode != ControlMode::DOWN_SUPPORT_PID &&
            control_mode != ControlMode::DOWN_SUPPORT_HOLD)
        {
            down_timeout_active_ = false;
        }
    }

    void RMRackPinionsOnefixedController::apply_pending_mode_reset_(const rclcpp::Time &time)
    {
        if (control_mode_reset_requested_.exchange(false, std::memory_order_relaxed))
        {
            reset_pid_and_stage_state_();
        }
        update_motion_timeout_state_(control_mode_.load(std::memory_order_relaxed), time);
    }

    void RMRackPinionsOnefixedController::finalize_cycle_command_()
    {
        switch (finalize_mode_)
        {
        case CommandFinalizeMode::PINION_PIPELINE:
            apply_pinion_command_saturation_();
            enforce_travel_limits_();
            motor_command_effort_ = pinion_command_effort_ * 2.0 * pinion_radius_;
            apply_motor_command_saturation_();
            pinion_command_effort_ =
                std::abs(pinion_radius_) > 1e-12 ? motor_command_effort_ / (2.0 * pinion_radius_) : 0.0;
            pre_pinion_command_effort_ = pinion_command_effort_;
            pre_motor_command_effort_ = motor_command_effort_;
            disable_detection_armed_ =
                is_disable_detection_mode_(control_mode_.load(std::memory_order_relaxed)) &&
                !limit_blocked_ &&
                (current_motion_mode_ == MotionMode::RISING ||
                 current_motion_mode_ == MotionMode::DOWNING ||
                 current_motion_mode_ == MotionMode::HOLDING);
            break;
        case CommandFinalizeMode::MOTOR_ONLY:
            apply_motor_command_saturation_();
            pinion_command_effort_ =
                std::abs(pinion_radius_) > 1e-12 ? motor_command_effort_ / (2.0 * pinion_radius_) : 0.0;
            pre_pinion_command_effort_ = pinion_command_effort_;
            pre_motor_command_effort_ = motor_command_effort_;
            disable_detection_armed_ = false;
            break;
        case CommandFinalizeMode::NONE:
        default:
            disable_detection_armed_ = false;
            break;
        }
        finalize_mode_ = CommandFinalizeMode::NONE;
    }

    bool RMRackPinionsOnefixedController::detect_motor_disable_()
    {
        if (!disable_detection_armed_ || std::abs(pre_motor_command_effort_) <= 1e-9)
        {
            disable_detect_counter_ = 0;
            return false;
        }

        if (std::abs(pre_motor_command_effort_ - motor_state_effort_) > params_.zero_effort_threshold)
        {
            ++disable_detect_counter_;
            return disable_detect_counter_ >= disable_detect_frames_;
        }

        disable_detect_counter_ = 0;
        return false;
    }

    void RMRackPinionsOnefixedController::enter_post_zero_hold_()
    {
        pinion_command_effort_ = 0.0;
        motor_command_effort_ = 0.0;
        finalize_mode_ = CommandFinalizeMode::NONE;
        disable_detection_armed_ = false;

        if (chainable_)
        {
            if (!reference_interfaces_.empty())
            {
                reference_interfaces_[EXPORT_PINION_COMMAND_EFFORT_INDEX_] = 0.0;
            }
            control_mode_.store(ControlMode::CHAINABLE, std::memory_order_relaxed);
        }
        else
        {
            control_mode_.store(ControlMode::HOLDING, std::memory_order_relaxed);
        }

        control_mode_reset_requested_.store(true, std::memory_order_relaxed);
        motion_session_reset_requested_.store(false, std::memory_order_relaxed);
        reset_pid_and_stage_state_();
        reset_motion_timeout_state_();
    }

    void RMRackPinionsOnefixedController::reset_control_mode_()
    {
        control_mode_.store(
            chainable_ ? ControlMode::CHAINABLE : ControlMode::HOLDING,
            std::memory_order_relaxed);
        control_mode_reset_requested_.store(true, std::memory_order_relaxed);
        motion_session_reset_requested_.store(false, std::memory_order_relaxed);
    }

    void RMRackPinionsOnefixedController::reset_runtime_flags_()
    {
        finalize_mode_ = CommandFinalizeMode::NONE;
        pinion_command_effort_ = 0.0;
        motor_command_effort_ = 0.0;
        limit_blocked_ = false;
        current_motion_mode_ = MotionMode::STOPPED;
        current_down_stage_ = 0;
        current_target_pinion_velocity_ = 0.0;
        current_friction_ff_ = 0.0;
        current_friction_viscous_term_ = 0.0;
        current_friction_static_term_ = 0.0;
        current_gravity_ff_ = 0.0;
        current_support_ff_ = 0.0;
        current_pid_debug_ = VelocityPid::DebugState{};
    }

    double RMRackPinionsOnefixedController::compute_friction_feedforward_(double target_velocity)
    {
        current_friction_viscous_term_ =
            friction_co_.load(std::memory_order_relaxed) * pinion_state_velocity_;
        current_friction_static_term_ = std::abs(target_velocity) > 1e-6 ?
            static_friction_.load(std::memory_order_relaxed) * std::copysign(1.0, target_velocity) :
            0.0;
        current_friction_ff_ = current_friction_viscous_term_ + current_friction_static_term_;
        return current_friction_ff_;
    }

    double RMRackPinionsOnefixedController::compute_velocity_pid_effort_(
        double target_velocity,
        const rclcpp::Duration &period)
    {
        current_target_pinion_velocity_ = target_velocity;
        const double output = velocity_pid_.compute(target_velocity, pinion_state_velocity_,
                                                    period.seconds());
        current_pid_debug_ = velocity_pid_.get_debug_state();
        return output;
    }

    double RMRackPinionsOnefixedController::select_non_chainable_pinion_effort_command_(
        const rclcpp::Time &time,
        const rclcpp::Duration &period)
    {
        apply_pending_mode_reset_(time);

        const double gravity_ff = gravity_pinion_effort_ff_.load(std::memory_order_relaxed);
        const double support_ff = support_pinion_effort_ff_.load(std::memory_order_relaxed);
        auto control_mode = control_mode_.load(std::memory_order_relaxed);

        current_gravity_ff_ = gravity_ff;
        current_support_ff_ = 0.0;

        auto enter_holding_now = [&]() {
            control_mode_.store(ControlMode::HOLDING, std::memory_order_relaxed);
            control_mode_reset_requested_.store(true, std::memory_order_relaxed);
            motion_session_reset_requested_.store(false, std::memory_order_relaxed);
            reset_pid_and_stage_state_();
            reset_motion_timeout_state_();
            disable_detection_armed_ = false;
            current_motion_mode_ = MotionMode::HOLDING;
            current_gravity_ff_ = gravity_ff;
            current_support_ff_ = 0.0;
            return holding_pinion_effort_ + gravity_ff;
        };

        switch (control_mode)
        {
        case ControlMode::RISING_PID:
        {
            current_motion_mode_ = MotionMode::RISING;
            if (rise_timeout_active_ && rise_timeout_ > 0.0 &&
                (time - rise_start_time_).seconds() > rise_timeout_)
            {
                RCLCPP_WARN(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: rise timeout detected in RISING_PID, entering HOLDING");
                return enter_holding_now();
            }
            if (detect_motor_disable_())
            {
                RCLCPP_WARN(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: motor disable detected in RISING_PID, entering HOLDING");
                return enter_holding_now();
            }
            const double pid_output = compute_velocity_pid_effort_(rise_target_pinion_velocity_,
                                                                   period);
            const double friction_ff = compute_friction_feedforward_(rise_target_pinion_velocity_);

            if(std::abs(pinion_state_velocity_) < block_velocity_tolerance_)
            {
                ++rise_frame_count_;
            }
            else
            {
                rise_frame_count_.store(0, std::memory_order_relaxed);
            }

            const uint32_t frame_count = rise_frame_count_.fetch_add(1,
                                                                     std::memory_order_relaxed) +
                                         1;
            if (frame_count >= rise_to_holding_frames_)
            {
                RCLCPP_INFO(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: rise to holding transition after %u frames",
                            frame_count);
                control_mode_.store(ControlMode::HOLDING, std::memory_order_relaxed);
                control_mode_reset_requested_.store(true, std::memory_order_relaxed);
                disable_detect_counter_ = 0;
                reset_motion_timeout_state_();
            }
            return pid_output + friction_ff + gravity_ff;
        }
        case ControlMode::DOWN_PID:
        {
            current_motion_mode_ = MotionMode::DOWNING;
            current_down_stage_ = 1;
            if (down_timeout_active_ && down_timeout_ > 0.0 &&
                (time - down_start_time_).seconds() > down_timeout_)
            {
                RCLCPP_WARN(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: down timeout detected in DOWN_PID, entering HOLDING");
                return enter_holding_now();
            }
            if (detect_motor_disable_())
            {
                RCLCPP_WARN(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: motor disable detected in DOWN_PID, entering HOLDING");
                return enter_holding_now();
            }
            const double pid_output = compute_velocity_pid_effort_(down_target_pinion_velocity_,
                                                                   period);
            const double friction_ff = compute_friction_feedforward_(down_target_pinion_velocity_);

            if (std::abs(pinion_state_velocity_) < block_velocity_tolerance_)
            {
                ++down_block_counter_;
            }
            else
            {
                down_block_counter_ = 0;
            }

            if (down_block_counter_ >= down_block_detect_frames_)
            {
                RCLCPP_INFO(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: down block detected after %u frames, entering DOWN_SUPPORT_PID",
                            down_block_counter_);
                control_mode_.store(ControlMode::DOWN_SUPPORT_PID, std::memory_order_relaxed);
                control_mode_reset_requested_.store(true, std::memory_order_relaxed);
            }
            return pid_output + friction_ff + gravity_ff;
        }
        case ControlMode::DOWN_SUPPORT_PID:
        {
            current_motion_mode_ = MotionMode::DOWNING;
            current_down_stage_ = 2;
            current_support_ff_ = support_ff;
            if (down_timeout_active_ && down_timeout_ > 0.0 &&
                (time - down_start_time_).seconds() > down_timeout_)
            {
                RCLCPP_WARN(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: down timeout detected in DOWN_SUPPORT_PID, entering HOLDING");
                return enter_holding_now();
            }
            if (detect_motor_disable_())
            {
                RCLCPP_WARN(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: motor disable detected in DOWN_SUPPORT_PID, entering HOLDING");
                return enter_holding_now();
            }
            const double pid_output = compute_velocity_pid_effort_(down_target_pinion_velocity_,
                                                                   period);
            const double friction_ff = compute_friction_feedforward_(down_target_pinion_velocity_);

            if (std::abs(pinion_state_velocity_) < block_velocity_tolerance_)
            {
                ++down_block_counter_;
            }
            else
            {
                down_block_counter_ = 0;
            }

            if (down_block_counter_ >= down_block_detect_frames_)
            {
                RCLCPP_INFO(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: down block detected after %u frames, entering DOWN_SUPPORT_HOLD",
                            down_block_counter_);
                control_mode_.store(ControlMode::DOWN_SUPPORT_HOLD, std::memory_order_relaxed);
                control_mode_reset_requested_.store(true, std::memory_order_relaxed);
                down_timeout_active_ = false;
            }
            return pid_output + friction_ff + gravity_ff + support_ff;
        }
        case ControlMode::DOWN_SUPPORT_HOLD:
            if (detect_motor_disable_())
            {
                RCLCPP_WARN(get_node()->get_logger(),
                            "RMRackPinionsOnefixedController: motor disable detected in DOWN_SUPPORT_HOLD, entering HOLDING");
                return enter_holding_now();
            }
            down_timeout_active_ = false;
            current_motion_mode_ = MotionMode::HOLDING;
            current_down_stage_ = 3;
            current_support_ff_ = support_ff;
            return gravity_ff + support_ff;
        case ControlMode::CHAINABLE:
        case ControlMode::HOLDING:
        default:
            disable_detect_counter_ = 0;
            current_motion_mode_ = MotionMode::HOLDING;
            return holding_pinion_effort_ + gravity_ff;
        }
    }

    void RMRackPinionsOnefixedController::apply_pinion_command_saturation_()
    {
        if (max_abs_pinion_effort_ <= 0.0)
        {
            return;
        }
        pinion_command_effort_ = std::clamp(
            pinion_command_effort_, -max_abs_pinion_effort_, max_abs_pinion_effort_);
    }

    void RMRackPinionsOnefixedController::apply_motor_command_saturation_()
    {
        if (max_abs_motor_effort_ <= 0.0)
        {
            return;
        }
        motor_command_effort_ = std::clamp(
            motor_command_effort_, -max_abs_motor_effort_, max_abs_motor_effort_);
    }

    void RMRackPinionsOnefixedController::enforce_travel_limits_()
    {
        if (params_.disable_travel_safety)
        {
            return;
        }

        const double low_limit = zero_pinion_position_;
        const double high_limit = zero_pinion_position_ + max_pinion_travel_;
        const double safe_holding_effort = holding_pinion_effort_ + current_gravity_ff_;

        if (pinion_state_position_ <= low_limit && pinion_command_effort_ < 0.0)
        {
            limit_blocked_ = true;
            pinion_command_effort_ = chainable_ ? 0.0 : std::max(safe_holding_effort, 0.0);
        }
        else if (pinion_state_position_ >= high_limit && pinion_command_effort_ > 0.0)
        {
            limit_blocked_ = true;
            pinion_command_effort_ = chainable_ ? 0.0 : std::min(safe_holding_effort, 0.0);
        }

        if (limit_blocked_)
        {
            current_motion_mode_ =
                std::abs(pinion_command_effort_) > 1e-9 ? MotionMode::HOLDING : MotionMode::STOPPED;
        }
    }

    void RMRackPinionsOnefixedController::process_zero_(const rclcpp::Time &time)
    {
        if (force_zero_requested_.exchange(false, std::memory_order_relaxed))
        {
            try
            {
                motor_circle_counter_->reset(motor_state_position_);
                motor_state_expand_position_ = 0.0;
                motor_linear_position_ = 0.0;
                pinion_state_position_ = zero_pinion_position_;
                zero_state_.store(RackZeroState::ZEROED, std::memory_order_relaxed);
                enter_post_zero_hold_();
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(
                    get_node()->get_logger(),
                    "RMRackPinionsOnefixedController: force zero failed: %s",
                    e.what());
                zero_state_.store(RackZeroState::ZERO_FAILED, std::memory_order_relaxed);
                current_motion_mode_ = MotionMode::ERROR;
                motor_command_effort_ = 0.0;
            }
            RCLCPP_INFO(get_node()->get_logger(),
                        "RMRackPinionsOnefixedController: force zero successful");
            return;
        }

        const auto zero_state = zero_state_.load(std::memory_order_relaxed);
        if (zero_state != RackZeroState::ZEROING)
        {
            if (zero_state != RackZeroState::ZEROED)
            {
                motor_command_effort_ = 0.0;
                pinion_command_effort_ = 0.0;
            }
            return;
        }

        current_motion_mode_ = MotionMode::ZEROING;
        pinion_command_effort_ = zeroing_motor_effort_command_ / (2.0 * pinion_radius_);
        motor_command_effort_ = zeroing_motor_effort_command_;
        finalize_mode_ = CommandFinalizeMode::MOTOR_ONLY;

        {
            std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
            if ((time - zero_start_time_).seconds() > params_.zero_timeout)
            {
                zero_state_.store(RackZeroState::ZERO_FAILED, std::memory_order_relaxed);
                pinion_command_effort_ = 0.0;
                motor_command_effort_ = 0.0;
                RCLCPP_ERROR(get_node()->get_logger(),
                             "RMRackPinionsOnefixedController: zero timeout");
                return;
            }
        }

        auto stable_delta = std::abs(motor_state_position_ - previous_zero_motor_position_);
        if (stable_delta > params_.maximum_rotational_range / 2.0)
        {
            stable_delta = params_.maximum_rotational_range - stable_delta;
        }

        double expected_zeroing_motor_effort = zeroing_motor_effort_command_;
        if (max_abs_motor_effort_ > 0.0)
        {
            expected_zeroing_motor_effort = std::clamp(
                expected_zeroing_motor_effort,
                -max_abs_motor_effort_,
                max_abs_motor_effort_);
        }

        if (stable_delta < params_.zero_position_tolerance &&
            std::abs(motor_state_effort_ - expected_zeroing_motor_effort) <
                params_.zero_effort_threshold)
        {
            ++zero_reach_limit_attempts_;
            if (zero_reach_limit_attempts_ % 20 == 0)
            {
                RCLCPP_INFO(
                    get_node()->get_logger(),
                    "RMRackPinionsOnefixedController: zeroing in progress, stable delta: %.6f, effort delta: %.6f, attempts: %d",
                    stable_delta,
                    std::abs(motor_state_effort_ - expected_zeroing_motor_effort),
                    zero_reach_limit_attempts_);
            }
        }
        else
        {
            zero_reach_limit_attempts_ = 0;
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 100,
                "RMRackPinionsOnefixedController: zeroing in progress, stable delta: %.6f, effort delta: %.6f",
                stable_delta,
                std::abs(motor_state_effort_ - expected_zeroing_motor_effort));
        }
        previous_zero_motor_position_ = motor_state_position_;

        if (zero_reach_limit_attempts_ >= params_.zero_stable_count)
        {
            try
            {
                motor_circle_counter_->reset(motor_state_position_);
                motor_state_expand_position_ = 0.0;
                motor_linear_position_ = 0.0;
                pinion_state_position_ = zero_pinion_position_;
                zero_state_.store(RackZeroState::ZEROED, std::memory_order_relaxed);
                enter_post_zero_hold_();
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(
                    get_node()->get_logger(),
                    "RMRackPinionsOnefixedController: zero reset failed: %s",
                    e.what());
                zero_state_.store(RackZeroState::ZERO_FAILED, std::memory_order_relaxed);
                pinion_command_effort_ = 0.0;
                motor_command_effort_ = 0.0;
                return;
            }
            RCLCPP_INFO(get_node()->get_logger(),
                        "RMRackPinionsOnefixedController: zero successful");
            return;
        }
    }

    void RMRackPinionsOnefixedController::write_motor_command_()
    {
        if (!command_interfaces_[WRITE_MOTOR_EFFORT_INDEX_].set_value(motor_command_effort_))
        {
            RCLCPP_ERROR_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 500,
                "RMRackPinionsOnefixedController: failed to write motor effort command");
        }
    }

    void RMRackPinionsOnefixedController::publish_bool_(
        const std::shared_ptr<BoolPublisher> &publisher, bool value)
    {
        if (publisher && publisher->trylock())
        {
            publisher->msg_.data = value;
            publisher->unlockAndPublish();
        }
    }

    void RMRackPinionsOnefixedController::publish_float_(
        const std::shared_ptr<FloatPublisher> &publisher, double value)
    {
        if (publisher && publisher->trylock())
        {
            publisher->msg_.data = static_cast<float>(value);
            publisher->unlockAndPublish();
        }
    }

    void RMRackPinionsOnefixedController::publish_int_(
        const std::shared_ptr<IntPublisher> &publisher, int8_t value)
    {
        if (publisher && publisher->trylock())
        {
            publisher->msg_.data = value;
            publisher->unlockAndPublish();
        }
    }

    void RMRackPinionsOnefixedController::publish_int32_(
        const std::shared_ptr<Int32Publisher> &publisher, int32_t value)
    {
        if (publisher && publisher->trylock())
        {
            publisher->msg_.data = value;
            publisher->unlockAndPublish();
        }
    }

    void RMRackPinionsOnefixedController::publish_zero_state_topic_()
    {
        publish_int_(zero_state_pub_,
                     static_cast<int8_t>(zero_state_.load(std::memory_order_relaxed)));
    }

    void RMRackPinionsOnefixedController::publish_state_topics_()
    {
        publish_int_(state_pub_, static_cast<int8_t>(current_motion_mode_));
    }

    void RMRackPinionsOnefixedController::publish_debug_topics_()
    {
        if (!debug_mode_)
        {
            return;
        }

        publish_int_(debug_motion_mode_pub_, static_cast<int8_t>(current_motion_mode_));
        publish_float_(debug_motor_state_effort_pub_, motor_state_effort_);
        publish_float_(debug_pinion_command_effort_pub_, pinion_command_effort_);
        publish_float_(debug_motor_command_effort_pub_, motor_command_effort_);
        publish_float_(debug_motor_expand_position_pub_, motor_state_expand_position_);
        publish_float_(debug_motor_linear_position_pub_, motor_linear_position_);
        publish_float_(debug_pinion_position_pub_, pinion_state_position_);
        publish_float_(debug_pinion_velocity_pub_, pinion_state_velocity_);
        publish_float_(debug_pinion_effort_pub_, pinion_state_effort_);
        publish_bool_(debug_limit_blocked_pub_, limit_blocked_);
        publish_float_(debug_target_pinion_velocity_pub_, current_target_pinion_velocity_);
        publish_float_(debug_friction_ff_pub_, current_friction_ff_);
        publish_float_(debug_friction_viscous_term_pub_, current_friction_viscous_term_);
        publish_float_(debug_friction_static_term_pub_, current_friction_static_term_);
        publish_float_(debug_gravity_ff_pub_, current_gravity_ff_);
        publish_float_(debug_support_ff_pub_, current_support_ff_);
        publish_int_(debug_down_stage_pub_, current_down_stage_);
        publish_int32_(debug_down_block_counter_pub_, down_block_counter_);
        publish_float_(debug_pid_error_pub_, current_pid_debug_.error);
        publish_float_(debug_pid_p_term_pub_, current_pid_debug_.p_term);
        publish_float_(debug_pid_i_term_pub_, current_pid_debug_.i_term);
        publish_float_(debug_pid_d_term_pub_, current_pid_debug_.d_term);
        publish_float_(debug_pid_output_pub_, current_pid_debug_.output);
        publish_float_(debug_pid_integral_state_pub_, current_pid_debug_.integral_state);
    }

    controller_interface::return_type
    RMRackPinionsOnefixedController::update_and_write_commands(
        const rclcpp::Time &time, const rclcpp::Duration &period)
    {
        reset_runtime_flags_();
        bool should_publish_on_exit = false;
        UpdateCycleGuard update_cycle_guard(*this, should_publish_on_exit);

        if (!update_motor_states_())
        {
            zero_state_.store(RackZeroState::ZERO_FAILED, std::memory_order_relaxed);
            current_motion_mode_ = MotionMode::ERROR;
            return controller_interface::return_type::OK;
        }

        if (zero_requested_.exchange(false, std::memory_order_relaxed))
        {
            start_zeroing_(time);
        }

        process_zero_(time);
        if (zero_state_.load(std::memory_order_relaxed) != RackZeroState::ZEROED)
        {
            return controller_interface::return_type::OK;
        }

        if (chainable_)
        {
            pinion_command_effort_ = reference_interfaces_[EXPORT_PINION_COMMAND_EFFORT_INDEX_];
            finalize_mode_ = CommandFinalizeMode::PINION_PIPELINE;
            current_motion_mode_ = std::abs(pinion_command_effort_) > 1e-9 ? MotionMode::DIRECT_EFFORT : MotionMode::STOPPED;
        }
        else
        {
            pinion_command_effort_ = select_non_chainable_pinion_effort_command_(time, period);
            finalize_mode_ = CommandFinalizeMode::PINION_PIPELINE;
        }

        if (!std::isfinite(pinion_command_effort_))
        {
            current_motion_mode_ = MotionMode::ERROR;
            pinion_command_effort_ = 0.0;
            finalize_mode_ = CommandFinalizeMode::PINION_PIPELINE;
        }

        should_publish_on_exit = true;
        return controller_interface::return_type::OK;
    }

} // namespace RM_hardware_interface
