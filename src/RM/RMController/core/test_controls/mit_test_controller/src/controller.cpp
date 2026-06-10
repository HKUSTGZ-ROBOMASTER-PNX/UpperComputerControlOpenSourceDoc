#include <mit_test_controller/mit_test_controller.hpp>

namespace RM_hardware_interface{

controller_interface::return_type RMMitTestController::update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period){

    // 输出和上一次的时间间隔
    #ifdef DEBUG

    try{
        auto msg = std_msgs::msg::Float32();
        msg.data = (time - last_time_).seconds();
        last_time_ = time;
        debug_time_interval_publisher_->try_publish(msg);
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(),"Exception during publishing debug time interval: %s",e.what());
    }

    #endif

    (void)time;
    (void)period;

    try{
        if(!chainable_){
            if(!watchdog_->is_triggered()){
                auto command_ptr = command_buffer_.readFromRT();
                if(command_ptr!=nullptr){
                    auto & command = *command_ptr;
                    // 位置环
                    reference_interfaces_[EXPORTED_COMMAND_POSITION_INDEX] = (command->position);
                    // 速度环
                    reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX] = (command->speed);
                }
                else{
                    reference_interfaces_[EXPORTED_COMMAND_POSITION_INDEX] = (0.0);
                    reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX] = (0.0);
                    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,"No command received yet, setting position and velocity commands to zero");
                }
                watchdog_->set_used();
            }
            else{
                // 看门狗触发，停止运动
                reference_interfaces_[EXPORTED_COMMAND_POSITION_INDEX] = state_interfaces_[READ_STATE_POSITION_INDEX].get_value();
                reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX] = 0.0;
                RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,"Watchdog triggered, setting position and velocity commands to current state");
            }
        }
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(),"Exception during reading command buffer: %s",e.what());
    }

    // 检查 DeadBand
    if(std::abs(reference_interfaces_[EXPORTED_COMMAND_POSITION_INDEX] - state_interfaces_[READ_STATE_POSITION_INDEX].get_value()) < dead_band_){
        reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX] = 0.0;
    }

    // 检查速度方向，和pos移动的方向是否一致
    double pos_dric = reference_interfaces_[EXPORTED_COMMAND_POSITION_INDEX] - state_interfaces_[READ_STATE_POSITION_INDEX].get_value();
    if(pos_dric * reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX] < 0.0){
        reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX] = - reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX];
    }



    // 开始更新机器人状态
    if(!model_mtx_.try_lock()){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,"Could not lock model mutex, skipping update");
        return controller_interface::return_type::OK;
    }
    std::lock_guard<std::mutex> lock(model_mtx_,std::adopt_lock);

    if(model_==nullptr){
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,"Model is null, cannot update");
        return controller_interface::return_type::OK;
    }

    // 开始从state interfaces读取数据
    Eigen::VectorXd q(model_->nq);
    Eigen::VectorXd dq(model_->nv);

    Eigen::VectorXd qd(model_->nq);
    Eigen::VectorXd dqd(model_->nv);
    Eigen::VectorXd ddqd(model_->nv);

    qd[0] = reference_interfaces_[EXPORTED_COMMAND_POSITION_INDEX];
    dqd[0] = reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX];
    ddqd[0] = 0.0;

    q[0] = state_interfaces_[READ_STATE_POSITION_INDEX].get_value();
    dq[0] = state_interfaces_[READ_STATE_VELOCITY_INDEX].get_value();

    // 计算正向运动学
    auto & data = *data_;
    pinocchio::forwardKinematics(*model_, data, q, dq);
    pinocchio::updateFramePlacements(*model_, data);

    // 计算MIT
    
    // 惯性矩阵
    auto M = pinocchio::crba(*model_, data, q);

    // 计算科里奥利与离心力矩阵
    auto C = pinocchio::computeCoriolisMatrix(*model_, data, q, dq);

    // 计算重力项
    auto G = pinocchio::computeGeneralizedGravity(*model_, data, q);

    // 计算控制输入
    Eigen::VectorXd tau = M*ddqd + C*dq + G;

    // pd
    double kp_val = kp.load();
    double kd_val = kd.load();
    double pos_err = qd[0] - q[0];
    double vel_err = dqd[0] - dq[0];
    double pd_control = kp_val * pos_err + kd_val * vel_err;

    double total_torque = tau[0] + pd_control;
    total_torque = total_torque;
    if(!command_interfaces_[WRITE_COMMAND_EFFORT_INDEX].set_value(total_torque)){
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,"Failed to set command effort interface value");
    }

    // 发布
    try{
        auto msg = std_msgs::msg::Float32();
        msg.data = static_cast<float>(state_interfaces_[READ_STATE_POSITION_INDEX].get_value());
        position_state_publisher_->try_publish(msg);

        msg.data = static_cast<float>(state_interfaces_[READ_STATE_VELOCITY_INDEX].get_value());
        velocity_state_publisher_->try_publish(msg);

        msg.data = static_cast<float>(state_interfaces_[READ_STATE_EFFORT_INDEX].get_value());
        effort_state_publisher_->try_publish(msg);

        msg.data = static_cast<float>(reference_interfaces_[EXPORTED_COMMAND_POSITION_INDEX]);
        position_reference_publisher_->try_publish(msg);

        msg.data = static_cast<float>(reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX]);
        velocity_reference_publisher_->try_publish(msg);
        
        msg.data = static_cast<float>(total_torque);
        effort_reference_publisher_->try_publish(msg);
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(),"Exception during publishing state/reference: %s",e.what());
    }


    return controller_interface::return_type::OK;


}



} // namespace RM_hardware_interface