#include "rm_chasis_power_controller/rm_chasis_power_controller.hpp"

namespace RM_hardware_interface{

controller_interface::return_type RMChasisPowerController::update_and_write_commands(const rclcpp::Time & , const rclcpp::Duration &){
    double total_real_power = 0.0;
    const double power_limit = power_limit_.load();

    for(int i=0; i<motor_count_; ++i){
        const auto & state_optional = state_interfaces_[i].get_optional();
        if(state_optional.has_value()){
            current_state_velocities_[i] = state_optional.value();
        }
        else{
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 500,"Failed to read velocity for motor %s", motor_names_[i].c_str());
            return controller_interface::return_type::OK;
        }
    }

    for(int i=0; i<motor_count_; ++i){
        current_ref_efforts_[i] = reference_interfaces_[i];
    }

    if(has_real_power_){
        const auto & power_state_optional = state_interfaces_[motor_count_].get_optional();
        if(power_state_optional.has_value()){
            total_real_power = power_state_optional.value();
        }
        else{
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 500,"Failed to read real power");
            return controller_interface::return_type::OK;
        }
    }

    // 总功率估计
    double total_power_estimate = 0.0;

    // update 电机模型
    for(int i=0; i<motor_count_; ++i){
        auto & motor_power_model = motor_power_models_[i];
        motor_power_model->update_state(current_state_velocities_[i], current_ref_efforts_[i]);
        estimated_powers_[i] = motor_power_model->estimate_power();
        total_power_estimate += estimated_powers_[i];
    }

    // 缩放系数
    double k = power_limit / total_power_estimate;
    if(k > 1.0){
        adjusted_effort_commands_ = current_ref_efforts_;
    }
    else{
        for(int i=0; i<motor_count_; ++i){
            double expect_power = k * estimated_powers_[i];
            adjusted_effort_commands_[i] = motor_power_models_[i]->get_expect_effort(expect_power);
        }
    }

    // 写入命令
    for(int i=0; i<motor_count_; ++i){
        if(!command_interfaces_[i].set_value(adjusted_effort_commands_[i])){
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 500,"Failed to write command for motor %s", motor_names_[i].c_str());
        }
    }

    //debug
    if(debug_){
        // 总功率限制
        if(total_power_limit_publisher_ && total_power_limit_publisher_->trylock()){
            total_power_limit_publisher_->msg_.data = static_cast<float>(power_limit);
            total_power_limit_publisher_->unlockAndPublish();
        }
        // 总功率估计
        if(total_power_estimate_publisher_ && total_power_estimate_publisher_->trylock()){
            total_power_estimate_publisher_->msg_.data = static_cast<float>(total_power_estimate);
            total_power_estimate_publisher_->unlockAndPublish();
        }
        // 实际总功率
        if(has_real_power_ && total_real_power_publisher_ && total_real_power_publisher_->trylock()){
            total_real_power_publisher_->msg_.data = static_cast<float>(total_real_power);
            total_real_power_publisher_->unlockAndPublish();
        }

        for(int i=0; i<motor_count_; ++i){
            // 功率估计值
            if(power_estimate_publishers_[i] && power_estimate_publishers_[i]->trylock()){
                power_estimate_publishers_[i]->msg_.data = static_cast<float>(estimated_powers_[i]);
                power_estimate_publishers_[i]->unlockAndPublish();
            }
            // 上游控制器输入
            if(effort_command_publishers_[i] && effort_command_publishers_[i]->trylock()){
                effort_command_publishers_[i]->msg_.data = static_cast<float>(current_ref_efforts_[i]);
                effort_command_publishers_[i]->unlockAndPublish();
            }
            // 实际下发力矩
            if(effort_cal_publishers_[i] && effort_cal_publishers_[i]->trylock()){
                effort_cal_publishers_[i]->msg_.data = static_cast<float>(adjusted_effort_commands_[i]);
                effort_cal_publishers_[i]->unlockAndPublish();
            }
            // 转速pub
            if(speed_publishers_[i] && speed_publishers_[i]->trylock()){
                speed_publishers_[i]->msg_.data = static_cast<float>(current_state_velocities_[i]);
                speed_publishers_[i]->unlockAndPublish();
            }
        }
    }

    return controller_interface::return_type::OK;

}

}
