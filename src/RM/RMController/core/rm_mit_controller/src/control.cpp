#include "rm_mit_controller/rm_mit_controller.hpp"

namespace RM_hardware_interface{

controller_interface::return_type RMMitController::update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period){
    (void)time;
    (void)period;
    return controller_interface::return_type::OK;
}

bool RMMitController::_update_current_state(){
    bool error_happened = false;

    if(!target_model_ || !target_data_){
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "target_model_ or target_data_ is null");
        return false;
    }

    const size_t joint_count = all_joint_names_.size();
    const size_t expected_state_interface_size = joint_count * READ_STATE_INTERFACE_SIZE;
    if(state_interfaces_.size() < expected_state_interface_size){
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "state_interfaces_ size mismatch, expected >= %zu, got %zu",
            expected_state_interface_size, state_interfaces_.size());
        return false;
    }

    // 构建state
    for(size_t i = 0; i < joint_count; ++i){
        auto optional_pos = state_interfaces_[i*READ_STATE_INTERFACE_SIZE + READ_STATE_INTERFACE_POSITION].get_optional(RT_INTERFACE_MAX_TRIES);
        auto optional_velocity = state_interfaces_[i*READ_STATE_INTERFACE_SIZE + READ_STATE_INTERFACE_VELOCITY].get_optional(RT_INTERFACE_MAX_TRIES);
        auto optional_effort = state_interfaces_[i*READ_STATE_INTERFACE_SIZE + READ_STATE_INTERFACE_EFFORT].get_optional(RT_INTERFACE_MAX_TRIES);
        const auto & joint_name = all_joint_names_[i];

        if(!optional_pos.has_value()){
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Failed to get state position interface value for joint %s", joint_name.c_str());
            state_p_(i) = 0.0;
            error_happened = true;
        }
        else{
            state_p_(i) = optional_pos.value();
        }

        if(!optional_velocity.has_value()){
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Failed to get state velocity interface value for joint %s", joint_name.c_str());
            state_v_(i) = 0.0;
            error_happened = true;
        }
        else{
            state_v_(i) = optional_velocity.value();
        }

        if(!optional_effort.has_value()){
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Failed to get state effort interface value for joint %s", joint_name.c_str());
            state_e_(i) = 0.0;
            error_happened = true;
        }
        else{
            state_e_(i) = optional_effort.value();
        }

    }

    if(error_happened){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,"Some state interface values are invalid, skip this control cycle");
        return false;
    }

    const size_t controlled_joint_count = controlled_joint_runtimes_.size();
    const long long confirm_frames_param = static_cast<long long>(params_.motor_disable_confirm_frames);
    const size_t confirm_frames = static_cast<size_t>(std::max(1LL, confirm_frames_param));
    std::vector<size_t> next_motor_disable_frame_counts(controlled_joint_count, 0);
    std::vector<bool> next_joint_motor_disabled(controlled_joint_count, false);
    bool any_motor_disabled = false;

    for(size_t i = 0; i < controlled_joint_count; ++i){
        const auto & joint_runtime = controlled_joint_runtimes_[i];
        const double enable_threshold = joint_runtime.motor_enable_threshold;
        bool is_motor_disabled = false;
        size_t frame_count = 0;

        if(enable_threshold > 0.0){
            const double effort_delta = std::abs(ref_e_(joint_runtime.model_index) - state_e_(joint_runtime.model_index));
            if(effort_delta > enable_threshold){
                const size_t previous_count =
                    i < motor_disable_frame_counts_.size() ? motor_disable_frame_counts_[i] : 0U;
                frame_count = std::min(previous_count + 1U, confirm_frames);
            }
            is_motor_disabled = frame_count >= confirm_frames;
        }

        const bool was_motor_disabled =
            i < joint_motor_disabled_.size() ? joint_motor_disabled_[i] : false;
        if(params_.dob_config.enabled &&
           is_motor_disabled &&
           !was_motor_disabled &&
           joint_runtime.disturbance_observer){
            joint_runtime.disturbance_observer->reset();
        }

        next_motor_disable_frame_counts[i] = frame_count;
        next_joint_motor_disabled[i] = is_motor_disabled;
        any_motor_disabled = any_motor_disabled || is_motor_disabled;
    }

    motor_disable_frame_counts_ = std::move(next_motor_disable_frame_counts);
    joint_motor_disabled_ = std::move(next_joint_motor_disabled);
    motor_enabled_.store(!any_motor_disabled, std::memory_order_relaxed);

    // 热路径里当前不会读取 frame placement，因此这里不刷新 placements。
    // 如果后续在 update() 路径中重新使用 frame API，需要恢复相应的 pinocchio placement 更新。

    if(should_compute_mass_matrix_){
        M_ = pinocchio::crba(*target_model_, *target_data_, state_p_);
        for(size_t i = 0; i < static_cast<size_t>(target_model_->nq); ++i){
            M_diag_(i) = M_(i,i);
        }
    }

    if(has_any_velocity_compensation_){
        nonlinear_effects_ = pinocchio::nonLinearEffects(*target_model_, *target_data_, state_p_, state_v_);
    }

    G_ = pinocchio::computeGeneralizedGravity(*target_model_, *target_data_, state_p_);

    return true;

}

bool RMMitController::_update_ref_state(){
    // 构建命令
    if(!chained_mode_){
        if(!watch_dog_){
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "watch_dog_ is null in non-chainable mode");
            return false;
        }

        auto command_msg_ptr = chained_command_buffer_.readFromRT();
        if(!command_msg_ptr || !(*command_msg_ptr) || watch_dog_->is_triggered()){
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000, "No topic command received yet");
            ref_p_ = state_p_;
            ref_v_ = state_v_;
            for(auto & joint_runtime : controlled_joint_runtimes_){
                if(joint_runtime.control_param){
                    joint_runtime.control_param->clear_integral();
                }
            }
        }
        else{
            ref_p_ = state_p_;
            ref_v_ = state_v_;
            auto & command_msg = **command_msg_ptr;
            for(auto & cmd : command_msg.commands){
                auto it = controlled_joint_name_to_model_index_map_.find(cmd.target_joint);
                if(it != controlled_joint_name_to_model_index_map_.end()){
                    const size_t model_index = it->second;
                    ref_p_(model_index) = cmd.target_position;
                    ref_v_(model_index) = cmd.target_velocity;
                }
                else{
                    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000, "Received command for uncontrolled joint: %s", cmd.target_joint.c_str());
                }
            }
            watch_dog_->set_used();
        }
    }
    else{
        const size_t expected_ref_interface_size = controlled_joint_runtimes_.size() * READ_REFERENCE_INTERFACE_SIZE;
        if(reference_interfaces_.size() < expected_ref_interface_size){
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "reference_interfaces_ size mismatch, expected >= %zu, got %zu",
                expected_ref_interface_size, reference_interfaces_.size());
            return false;
        }
        // 从 reference_interfaces_ 读取命令
        for(size_t i=0;i<controlled_joint_runtimes_.size();++i){
            const auto & joint_runtime = controlled_joint_runtimes_[i];
            ref_p_(joint_runtime.model_index) = reference_interfaces_[i*READ_REFERENCE_INTERFACE_SIZE + READ_REFERENCE_INTERFACE_POSITION];
            ref_v_(joint_runtime.model_index) = reference_interfaces_[i*READ_REFERENCE_INTERFACE_SIZE + READ_REFERENCE_INTERFACE_VELOCITY];
        }
    }

    // 检测速度方向和位置误差方向是否一致
    if(!chained_mode_){
        for(const auto & joint_runtime : controlled_joint_runtimes_){
            const double pos_err = ref_p_(joint_runtime.model_index) - state_p_(joint_runtime.model_index);
            if(pos_err * ref_v_(joint_runtime.model_index) < 0.0){
                ref_v_(joint_runtime.model_index) = - ref_v_(joint_runtime.model_index);
            }
        }
    }

    return true;
}

double RMMitController::_compute_joint_compensation_torque(const ControlledJointRuntime & joint_runtime) const{
    const size_t model_index = joint_runtime.model_index;
    double torque =
        (has_any_velocity_compensation_ && joint_runtime.enable_velocity_compensation) ?
        nonlinear_effects_(model_index) :
        G_(model_index);

    const double fc = joint_runtime.coulomb_friction_param->get_value();
    const double fv = joint_runtime.viscous_friction_param->get_value();
    if(fc == 0.0 && fv == 0.0){
        return torque;
    }

    const double velocity = state_v_(model_index);
    torque += fv * velocity;
    if(fc != 0.0){
        const double alpha = joint_runtime.coulomb_friction_tanh_smooth_alpha_param->get_value();
        torque += std::tanh(alpha * velocity) * fc;
    }

    return torque;
}

bool RMMitController::_control_model_gravity(){
    // 写入命令
    for(size_t i=0;i<controlled_joint_runtimes_.size();++i){
        const auto & joint_runtime = controlled_joint_runtimes_[i];
        if(!_write_into_mit_interface(
            state_p_(joint_runtime.model_index),
            state_v_(joint_runtime.model_index),
            _compute_joint_compensation_torque(joint_runtime),
            joint_runtime,
            i,
            true
        )){
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Failed to write into MIT interface for joint %s", joint_runtime.name.c_str());
        }
    }

    return true;

}

void RMMitController::_compute_cartesian_force_extra_torque(const rclcpp::Time & time){
    extra_tau_controlled_.setZero();

    if(!target_model_ || !target_data_){
        return;
    }

    const auto * force_state = cartesian_force_state_buffer_.readFromRT();
    if(!force_state || !force_state->valid){
        return;
    }

    if(force_state->valid_for_ns <= 0){
        return;
    }
    if(time.nanoseconds() - force_state->received_time_ns >= force_state->valid_for_ns){
        return;
    }

    if(force_state->anchor_frame_id >= static_cast<pinocchio::FrameIndex>(target_model_->nframes)){
        return;
    }
    if(force_state->target_joint_id >= static_cast<pinocchio::JointIndex>(target_model_->njoints)){
        return;
    }
    if(target_model_->frames[force_state->anchor_frame_id].type != pinocchio::BODY){
        return;
    }
    if(target_model_->frames[force_state->anchor_frame_id].parentJoint != force_state->target_joint_id){
        return;
    }

    computeJointJacobians(*target_model_, *target_data_, state_p_);

    // Wrench and Jacobian are both expressed at the anchor BODY frame origin in LOCAL coordinates.
    cartesian_force_jacobian_.setZero();
    pinocchio::getFrameJacobian(
        *target_model_,
        *target_data_,
        force_state->anchor_frame_id,
        pinocchio::LOCAL,
        cartesian_force_jacobian_);

    Eigen::Matrix<double, 6, 1> wrench_anchor_local;
    for(size_t i = 0; i < force_state->wrench_anchor_local.size(); ++i){
        wrench_anchor_local(static_cast<Eigen::Index>(i)) = force_state->wrench_anchor_local[i];
    }

    tau_model_extra_.noalias() = cartesian_force_jacobian_.transpose() * wrench_anchor_local;
    for(size_t i = 0; i < controlled_joint_runtimes_.size(); ++i){
        const auto & joint_runtime = controlled_joint_runtimes_[i];
        if(joint_runtime.velocity_index >= static_cast<size_t>(tau_model_extra_.size())){
            continue;
        }
        extra_tau_controlled_(i) = tau_model_extra_(joint_runtime.velocity_index);
    }
}

bool RMMitController::_control_model_impedance(const rclcpp::Time & time){
    _compute_cartesian_force_extra_torque(time);

    if(params_.dob_config.enabled){
        // 更新dob观测器
        for(size_t i=0;i<controlled_joint_runtimes_.size();++i){
            auto & joint_runtime = controlled_joint_runtimes_[i];
            const double compensation_torque = _compute_joint_compensation_torque(joint_runtime);
            const double known_ff = compensation_torque + extra_tau_controlled_(i);
            double effort_ff = known_ff;
            const bool motor_disabled = i < joint_motor_disabled_.size() ? joint_motor_disabled_[i] : false;
            if(!motor_disabled && joint_runtime.disturbance_observer){
                effort_ff += joint_runtime.disturbance_observer->update(
                    state_v_(joint_runtime.model_index),
                    tau_command_previous_(i),
                    known_ff,
                    M_diag_(joint_runtime.model_index));
            }

            if(!_write_into_mit_interface(
                ref_p_(joint_runtime.model_index),
                ref_v_(joint_runtime.model_index),
                effort_ff,
                joint_runtime,
                i
            )){
                RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                    "Failed to write into MIT interface for joint %s", joint_runtime.name.c_str());
            }
        }
        return true;
    }

    for(size_t i=0;i<controlled_joint_runtimes_.size();++i){
        const auto & joint_runtime = controlled_joint_runtimes_[i];
        if(!_write_into_mit_interface(
            ref_p_(joint_runtime.model_index),
            ref_v_(joint_runtime.model_index),
            _compute_joint_compensation_torque(joint_runtime) + extra_tau_controlled_(i),
            joint_runtime,
            i
        )){
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Failed to write into MIT interface for joint %s", joint_runtime.name.c_str());
        }
    }

    return true;

}

/**
 * @brief 力-势混合控制模式，在机械臂世界坐标系下实现对于末端力的控制
 */
bool RMMitController::_control_model_force_potential_mixing(){

    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
        "Force-Potential Mixing control mode is not implemented yet");

    return false;
}

MITControllerMode RMMitController::_get_current_control_mode(){
    const MITControllerMode current_mode = current_control_mode_.load();
    const bool previous_safe_restore_mode = safe_restore_mode_.load();
    const bool current_motor_disabled = !motor_enabled_.load(std::memory_order_relaxed);
    bool has_large_position_error = false;

    for(const auto & joint_runtime : controlled_joint_runtimes_){
        const double threshold = previous_safe_restore_mode
            ? joint_runtime.safe_restore_restore_threshold
            : joint_runtime.safe_restore_trigger_threshold;
        if(threshold > 0.0){
            const double pos_err = std::abs(ref_p_(joint_runtime.model_index) - state_p_(joint_runtime.model_index));
            if(pos_err > threshold){
                has_large_position_error = true;
            }
        }
    }

    const bool enter_safe_restore =
        safe_restore_enabled_.load() &&
        current_mode != MITControllerMode::GRAVITY &&
        has_large_position_error &&
        (current_motor_disabled || previous_motor_disabled_ || previous_safe_restore_mode);

    if(enter_safe_restore){
        if(!previous_safe_restore_mode){
            RCLCPP_WARN(get_node()->get_logger(),
                "Entering SAFE_RESTORE mode due to motor disable history and large position error");
        }
        safe_restore_mode_.store(true);
        previous_motor_disabled_ = current_motor_disabled;
        return MITControllerMode::SAFE_RESTORE;
    }

    if(previous_safe_restore_mode){
        RCLCPP_INFO(get_node()->get_logger(),
            "Exiting SAFE_RESTORE mode, returning to previous control mode");
    }

    safe_restore_mode_.store(false);
    previous_motor_disabled_ = current_motor_disabled;
    return current_mode;
}

bool RMMitController::_control_model_safe_restore(){
    for(size_t i=0;i<controlled_joint_runtimes_.size();++i){
        const auto & joint_runtime = controlled_joint_runtimes_[i];
        const size_t model_index = joint_runtime.model_index;
        const double effort_ff_limit = std::abs(joint_runtime.effort_ff_max_param->get_value());
        double cff = std::clamp(_compute_joint_compensation_torque(joint_runtime), -effort_ff_limit, effort_ff_limit);

        const double restore_kp = joint_runtime.safe_restore_kp_param ?
            joint_runtime.safe_restore_kp_param->get_value() :
            0.0;
        const double restore_kd = joint_runtime.safe_restore_kd_param ?
            joint_runtime.safe_restore_kd_param->get_value() :
            0.0;
        // 位置/速度误差沿用阻抗控制的 ref_p/ref_v，只切换为更弱的 safe restore kp/kd
        const double pos_err = ref_p_(model_index) - state_p_(model_index);
        const double vel_err = ref_v_(model_index) - state_v_(model_index);
        // 计算控制力/力矩
        double effort = restore_kp * pos_err + restore_kd * vel_err + cff;
        effort = std::clamp(effort, -joint_runtime.control_param->get_max_output(), joint_runtime.control_param->get_max_output());

        // 输出这里的每一项
        // RCLCPP_INFO(get_node()->get_logger(),
        //     "SAFE_RESTORE control for joint %s: pos_err=%.4f, vel_err=%.4f, cff=%.4f, effort=%.4f, kp=%.4f, kd=%.4f",
        //     joint_runtime.name.c_str(), pos_err, vel_err, cff, effort, restore_kp, restore_kd);

        ref_e_(model_index) = effort;
        tau_command_previous_(i) = effort;

        if(!_write_joint_command_interfaces(
            joint_runtime,
            ref_p_(model_index),
            ref_v_(model_index),
            cff,
            restore_kp,
            restore_kd,
            effort,
            true)){
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Failed to write safe restore command interfaces for joint %s", joint_runtime.name.c_str());
        }
    }

    return true;
}

void RMMitController::_refresh_publisher_subscription_caches(){
    has_active_control_model_subscriber_cache_.store(
        control_model_raw_publisher_ &&
            (control_model_raw_publisher_->get_subscription_count() +
             control_model_raw_publisher_->get_intra_process_subscription_count()) > 0U,
        std::memory_order_relaxed
    );

    bool has_any_debug_subscriber = false;
    for(auto & debug_publisher : joint_debug_publishers_){
        debug_publisher.refresh_subscription_cache();
        has_any_debug_subscriber = has_any_debug_subscriber || debug_publisher.has_active_subscriber();
    }
    has_any_active_debug_subscriber_cache_.store(has_any_debug_subscriber, std::memory_order_relaxed);

    for(auto & joint_runtime : controlled_joint_runtimes_){
        if(joint_runtime.disturbance_observer){
            joint_runtime.disturbance_observer->refresh_debug_output_subscription_cache();
        }
    }
}

void RMMitController::_publish_control_mode(MITControllerMode mode){
    if(!control_model_publisher_ ||
       !has_active_control_model_subscriber_cache_.load(std::memory_order_relaxed)){
        return;
    }

    if(mode != control_model_msg_mode_){
        control_model_msg_.data = mit_controller_mode_to_string(mode);
        control_model_msg_mode_ = mode;
    }
    control_model_publisher_->try_publish(control_model_msg_);
}

controller_interface::return_type RMMitController::update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period){

    (void)time;
    (void)period;

    // 模型动态负载更新，并持有锁

    // 获取锁
    std::unique_lock<std::timed_mutex> lock(target_model_mtx_, std::defer_lock);
    if(!lock.try_lock_for(RT_MODEL_LOCK_TIMEOUT)){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "Failed to acquire model mutex within %ld us, skipping control cycle",
            RT_MODEL_LOCK_TIMEOUT.count());
        return controller_interface::return_type::OK;
    }

    if(!target_model_ || !original_model_){
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "target_model_ or original_model_ is null");
        return controller_interface::return_type::OK;
    }

    if(clean_model_.load()){
        *target_model_ = *original_model_;
        clean_model_.store(false);
    }

    apply_gravity_tf_locked();

    // 更新当前状态
    if(!_update_current_state()){
        return controller_interface::return_type::OK;
    }

    // 更新参考状态
    if(!_update_ref_state()){
        return controller_interface::return_type::OK;
    }

    // 根据控制模式计算控制命令
    MITControllerMode mode = _get_current_control_mode();
    bool control_success = false;
    switch(mode){
        case MITControllerMode::GRAVITY:
            control_success = _control_model_gravity();
            break;
        case MITControllerMode::IMPEDANCE:
            control_success = _control_model_impedance(time);
            break;
        case MITControllerMode::FORCE_POTENTIAL_MIXING:
            control_success = _control_model_force_potential_mixing();
            break;
        case MITControllerMode::SAFE_RESTORE:
            control_success = _control_model_safe_restore();
            break;
        default:
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Current control mode is UNDEFINED, cannot compute control commands");
            return controller_interface::return_type::OK;
    }
    // 发布状态
    _publish_control_mode(mode);

    if(!control_success){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "Control computation or writing commands failed in this cycle");
    }

    // 输出 topic
    if(debug_mode_ && has_any_active_debug_subscriber_cache_.load(std::memory_order_relaxed)){
        for(size_t i=0;i<joint_debug_publishers_.size();++i){
            joint_debug_publishers_[i].publish(state_p_(i), state_v_(i), state_e_(i), ref_p_(i), ref_v_(i), ref_e_(i));
        }
    }

    return controller_interface::return_type::OK;
}


/**
 * @brief 写入控制接口，模拟mit控制器，如果写入电机是mit支持电机，则会交给电机计算，反之则由本控制器计算
 * @param pos_des 期望位置
 * @param vel_des 期望速度
 * @param effort_ff 前馈力/力矩
 * @param controlled_index 关节在受控关节运行时数组中的索引
 * @return 是否写入成功
 */
bool RMMitController::_write_into_mit_interface(
    double pos_des,
    double vel_des,
    double effort_ff,
    const ControlledJointRuntime & joint_runtime,
    size_t controlled_index,
    bool only_write_effort
){
    if(controlled_index >= controlled_joint_runtimes_.size()){
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "controlled index out of range: %zu (controlled joints size: %zu)",
            controlled_index, controlled_joint_runtimes_.size());
        return false;
    }

    const size_t model_index = joint_runtime.model_index;
    if(!joint_runtime.control_param){
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "invalid PID handle for joint %s (model index: %zu)",
            joint_runtime.name.c_str(), model_index);
        return false;
    }

    // 限制 effort_ff
    const double effort_ff_max = std::abs(joint_runtime.effort_ff_max_param->get_value());
    effort_ff = std::clamp(effort_ff, -effort_ff_max, effort_ff_max);

    // 填充 tau_command_previous_
    tau_command_previous_(controlled_index) = joint_runtime.control_param->compute(
        pos_des,
        vel_des,
        state_p_(model_index),
        state_v_(model_index),
        effort_ff,
        false
    );

    // 计算得到 ref_e_
    if(!only_write_effort){
        ref_e_(model_index) = tau_command_previous_(controlled_index);
    }
    else{
        ref_e_(model_index) = effort_ff;
    }

    return _write_joint_command_interfaces(
        joint_runtime,
        pos_des,
        vel_des,
        effort_ff,
        only_write_effort ? 0.0 : joint_runtime.control_param->get_kp(),
        only_write_effort ? 0.0 : joint_runtime.control_param->get_kd(),
        ref_e_(model_index));
}

bool RMMitController::_write_joint_command_interfaces(
    const ControlledJointRuntime & joint_runtime,
    double pos_des,
    double vel_des,
    double effort_ff,
    double kp,
    double kd,
    double effort,
    bool continue_on_failure
){
    const size_t start_index = joint_runtime.command_interface_start_index;
    if(joint_runtime.mit_motor_support){
        bool success = true;
        auto try_set = [this, &joint_runtime, continue_on_failure, &success](
            size_t interface_index,
            double value,
            const char * error_message) -> bool {
            if(!command_interfaces_[interface_index].set_value(value, RT_INTERFACE_MAX_TRIES)){
                RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                    error_message, joint_runtime.name.c_str());
                success = false;
                return continue_on_failure;
            }
            return true;
        };
        if(start_index + WRITE_MIT_INTERFACE_KD >= command_interfaces_.size()){
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "command_interfaces_ out of range for MIT joint %s, start index %zu, size %zu",
                joint_runtime.name.c_str(), start_index, command_interfaces_.size());
            return false;
        }
        if(!try_set(
            start_index + WRITE_MIT_INTERFACE_POSITION_DES,
            pos_des,
            "Failed to set position command interface value for joint %s")){
            return false;
        }
        if(!try_set(
            start_index + WRITE_MIT_INTERFACE_VELOCITY_DES,
            vel_des,
            "Failed to set velocity command interface value for joint %s")){
            return false;
        }
        if(!try_set(
            start_index + WRITE_MIT_INTERFACE_EFFORT_FF,
            effort_ff,
            "Failed to set effort_ff command interface value for joint %s")){
            return false;
        }
        if(!try_set(
            start_index + WRITE_MIT_INTERFACE_KP,
            kp,
            "Failed to set kp command interface value for joint %s")){
            return false;
        }
        if(!try_set(
            start_index + WRITE_MIT_INTERFACE_KD,
            kd,
            "Failed to set kd command interface value for joint %s")){
            return false;
        }
        return success;
    }

    if(start_index >= command_interfaces_.size()){
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "command_interfaces_ out of range for effort joint %s, start index %zu, size %zu",
            joint_runtime.name.c_str(), start_index, command_interfaces_.size());
        return false;
    }
    if(!command_interfaces_[start_index].set_value(effort, RT_INTERFACE_MAX_TRIES)){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "Failed to set effort command interface value for joint %s", joint_runtime.name.c_str());
        return false;
    }
    return true;
}

} // namespace RM_hardware_interface
