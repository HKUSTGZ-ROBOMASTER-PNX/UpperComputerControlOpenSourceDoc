#include "rm_speed_effor_controller/rm_speed_effor_controller.hpp"

namespace RM_hardware_interface
{

RMSpeedEffortController::RMSpeedEffortController()
  :controller_interface::ChainableControllerInterface() {}

controller_interface::CallbackReturn RMSpeedEffortController::on_init()
{

    try {
        param_listener_ = std::make_shared<rm_speed_effor_controller::ParamListener>(get_node());
    } catch(const std::exception & e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Could not initialize parameters: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface> RMSpeedEffortController::
on_export_reference_interfaces()
{
    RCLCPP_INFO(get_node()->get_logger(), "Exporting reference interfaces for chainable motors.");

    // ROS2 要求
    reference_interfaces_.clear();
    reference_interfaces_.resize(motor_controllers_.size(), 0.0);

    // 为每个 chainable 的电机导出 reference interface
    std::vector<hardware_interface::CommandInterface> reference_interfaces;

    for(size_t i = 0; i < motor_controllers_.size(); ++i) {
        reference_interfaces.push_back(hardware_interface::CommandInterface(
            std::string(get_node()->get_name()) + "/" + motor_controllers_[i]->joint_name,
            "velocity",
            motor_controllers_[i]->export_speed_command_chain_.get()
        ));
        RCLCPP_INFO(get_node()->get_logger(), "Exporting reference interface: %s/%s/velocity",
            get_node()->get_name(), motor_controllers_[i]->joint_name.c_str());
    }

    return reference_interfaces;
}

controller_interface::CallbackReturn RMSpeedEffortController::on_cleanup(
    const rclcpp_lifecycle::State & previous_state)
{
    RCLCPP_INFO(get_node()->get_logger(), "cleaning up from state %s",
      previous_state.label().c_str());

    motor_controllers_.clear();
    external_commands_.clear();
    watch_dog_.reset();

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration RMSpeedEffortController::
command_interface_configuration() const
{
    RCLCPP_INFO(get_node()->get_logger(), "Configuring command interfaces.");
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    // 为每个关节添加 effort command interface
    // params_.effort_command_name 已在 on_configure 中填充完毕
    for(size_t i = 0; i < params_.joint.size(); ++i) {
        config.names.push_back(params_.effort_command_name[i]);
    }

    return config;
}

controller_interface::InterfaceConfiguration RMSpeedEffortController::state_interface_configuration()
const
{
    RCLCPP_INFO(get_node()->get_logger(), "Configuring state interfaces.");
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    // 为每个关节添加 speed 和 effort state interface
    // params_ 数组已在 on_configure 中填充完毕
    for(size_t i = 0; i < params_.joint.size(); ++i) {
        config.names.push_back(params_.speed_state_name[i]);
        config.names.push_back(params_.effort_state_name[i]);
    }

    return config;
}


controller_interface::CallbackReturn RMSpeedEffortController::on_activate(
    const rclcpp_lifecycle::State & previous_state)
{
    RCLCPP_INFO(get_node()->get_logger(), "activating from state %s",
          previous_state.label().c_str());

    // 重置看门狗
    if(watch_dog_) {
        watch_dog_->reset();
    }

    for(auto & motor : motor_controllers_) {
        motor->reset_velocity_filter();
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMSpeedEffortController::on_deactivate(
    const rclcpp_lifecycle::State & previous_state)
{
    RCLCPP_INFO(get_node()->get_logger(), "deactivating from state %s",
      previous_state.label().c_str());

    // 将所有命令置零
    for(auto & motor : motor_controllers_) {
        motor->speed_command_ = 0.0;
        motor->effort_command_ = 0.0;
        motor->reset_velocity_filter();
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

void RMSpeedEffortController::speed_command_callback(
    const std_msgs::msg::Float32MultiArray::ConstSharedPtr msg)
{
    speed_command_buffer_.writeFromNonRT(msg);

    // 先完成缓冲写入，再将命令源标记为新鲜，避免 RT 侧看到“watchdog 已刷新但数据尚未可读”的窗口
    if(watch_dog_) {
        watch_dog_->reset();
    }
}

controller_interface::return_type RMSpeedEffortController::update_reference_from_subscribers(
    const rclcpp::Time & time, const rclcpp::Duration & period)
{
    (void)time;
    (void)period;
    // 回调已经更新了 buffer，这里不需要做任何事
    return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn RMSpeedEffortController::on_configure(
    const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(get_node()->get_logger(), "configuring controller.");
    params_ = param_listener_->get_params();

    // 检查配置合法性

    size_t num_joints = params_.joint.size();

    if(num_joints == 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "No joints specified in configuration!");
        return controller_interface::CallbackReturn::ERROR;
    }

    // 检查数组参数长度（只有chainable支持单值扩展，其他必须为空或完整匹配）
    auto check_array_size_strict = [&](const auto & array, const std::string & name) -> bool {
          if(array.empty() || array.size() == num_joints) {
              return true;
          }
          RCLCPP_ERROR(get_node()->get_logger(),
            "Parameter %s size (%zu) must be 0 or equal to number of joints (%zu)",
            name.c_str(), array.size(), num_joints);
          return false;
      };

    auto check_array_size_with_single = [&](const auto & array, const std::string & name) -> bool {
          if(array.empty() || array.size() == 1 || array.size() == num_joints) {
              return true;
          }
          RCLCPP_ERROR(get_node()->get_logger(),
            "Parameter %s size (%zu) must be 0, 1, or equal to number of joints (%zu)",
            name.c_str(), array.size(), num_joints);
          return false;
      };

    // interface名称参数：只能为空或完整匹配
    if(!check_array_size_strict(params_.effort_command_name, "effort_command_name")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.speed_state_name, "speed_state_name")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.effort_state_name, "effort_state_name")) {
        return controller_interface::CallbackReturn::ERROR;
    }

    // chainable参数：支持单值扩展
    if(!check_array_size_with_single(params_.chainable, "chainable")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_with_single(params_.velocity_state_cutoff_hz,
          "velocity_state_cutoff_hz"))
    {
        return controller_interface::CallbackReturn::ERROR;
    }

    // PID参数：只能为空或完整匹配
    if(!check_array_size_strict(params_.Kp, "Kp")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.Ki, "Ki")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.Kd, "Kd")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.MaxOut, "MaxOut")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.DeadBand, "DeadBand")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.IntegralLimit, "IntegralLimit")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.CoefA, "CoefA")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.CoefB, "CoefB")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.front_feed, "front_feed")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.static_friction, "static_friction")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.friction_co, "friction_co")) {
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!check_array_size_strict(params_.derivative_only_on_measurement,
      "derivative_only_on_measurement")) {return controller_interface::CallbackReturn::ERROR;}

    // 填充配置参数到 params_ 中

    // 填充 effort_command_name（只支持空数组填充默认值）
    if(params_.effort_command_name.empty()) {
        params_.effort_command_name.resize(num_joints);
        for(size_t i = 0; i < num_joints; ++i) {
            params_.effort_command_name[i] = params_.joint[i] + "/effort";
        }
    }

    // 填充 speed_state_name（只支持空数组填充默认值）
    if(params_.speed_state_name.empty()) {
        params_.speed_state_name.resize(num_joints);
        for(size_t i = 0; i < num_joints; ++i) {
            params_.speed_state_name[i] = params_.joint[i] + "/velocity";
        }
    }

    // 填充 effort_state_name（只支持空数组填充默认值）
    if(params_.effort_state_name.empty()) {
        params_.effort_state_name.resize(num_joints);
        for(size_t i = 0; i < num_joints; ++i) {
            params_.effort_state_name[i] = params_.joint[i] + "/effort";
        }
    }

    // 填充 chainable（支持单值扩展）
    if(params_.chainable.empty()) {
        params_.chainable.resize(num_joints, false);
    } else if(params_.chainable.size() == 1) {
        bool val = params_.chainable[0];
        params_.chainable.resize(num_joints, val);
    }

    // 填充 velocity_state_cutoff_hz（支持单值扩展）
    if(params_.velocity_state_cutoff_hz.empty()) {
        params_.velocity_state_cutoff_hz.resize(num_joints, 0.0);
    } else if(params_.velocity_state_cutoff_hz.size() == 1) {
        double val = params_.velocity_state_cutoff_hz[0];
        params_.velocity_state_cutoff_hz.resize(num_joints, val);
    }

    // 填充 Kp（只支持空数组填充默认值）
    if(params_.Kp.empty()) {
        params_.Kp.resize(num_joints, 0.0);
    }

    // 填充 Ki（只支持空数组填充默认值）
    if(params_.Ki.empty()) {
        params_.Ki.resize(num_joints, 0.0);
    }

    // 填充 Kd（只支持空数组填充默认值）
    if(params_.Kd.empty()) {
        params_.Kd.resize(num_joints, 0.0);
    }

    // 填充 MaxOut（只支持空数组填充默认值）
    if(params_.MaxOut.empty()) {
        params_.MaxOut.resize(num_joints, 0.0);
    }

    // 填充 DeadBand（只支持空数组填充默认值）
    if(params_.DeadBand.empty()) {
        params_.DeadBand.resize(num_joints, 0.0);
    }

    // 填充 IntegralLimit（只支持空数组填充默认值）
    if(params_.IntegralLimit.empty()) {
        params_.IntegralLimit.resize(num_joints, 0.0);
    }

    // 填充 CoefA（只支持空数组填充默认值）
    if(params_.CoefA.empty()) {
        params_.CoefA.resize(num_joints, 0.0);
    }

    // 填充 CoefB（只支持空数组填充默认值）
    if(params_.CoefB.empty()) {
        params_.CoefB.resize(num_joints, 1e9);
    }

    // 填充 front_feed（只支持空数组填充默认值）
    if(params_.front_feed.empty()) {
        params_.front_feed.resize(num_joints, 0.0);
    }

    // 填充 static_friction（只支持空数组填充默认值）
    if(params_.static_friction.empty()) {
        params_.static_friction.resize(num_joints, 0.0);
    }

    // 填充 friction_co（只支持空数组填充默认值）
    if(params_.friction_co.empty()) {
        params_.friction_co.resize(num_joints, 0.0);
    }

    // derivative_only_on_measurement （只支持空数组填充默认值）
    if(params_.derivative_only_on_measurement.empty()) {
        params_.derivative_only_on_measurement.resize(num_joints, false);
    }

    // debug模式
    debug_mode_ = params_.debug_mode;

    if(debug_mode_) {
        debug_time_interval_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
            get_node()->create_publisher<std_msgs::msg::Float32>(
                std::string(get_node()->get_name()) + "/time_interval", 1));
        RCLCPP_INFO(get_node()->get_logger(), "Created debug publisher: %s/time_interval",
        get_node()->get_name());

        debug_loop_time_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
            get_node()->create_publisher<std_msgs::msg::Float32>(
                std::string(get_node()->get_name()) + "/loop_time", 1));
        RCLCPP_INFO(get_node()->get_logger(), "Created debug publisher: %s/loop_time",
        get_node()->get_name());

        last_time_ = get_node()->now();
    }

    // 设置看门狗
    watch_dog_ = std::make_shared<Watchdog>(params_.reference_timeout);
    RCLCPP_INFO(get_node()->get_logger(), "Watchdog timeout set to: %f seconds",
      params_.reference_timeout);

    // 确定 command_topic
    std::string command_topic = params_.command_topic.empty() ?
      (std::string(get_node()->get_name()) + "/speed_command") : params_.command_topic;

    // 创建 Float32MultiArray 订阅器
    speed_command_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float32MultiArray>(
        command_topic, 1,
        std::bind(&RMSpeedEffortController::speed_command_callback, this, std::placeholders::_1)
    );
    RCLCPP_INFO(get_node()->get_logger(), "Created speed command subscriber: %s",
      command_topic.c_str());

    // 为每个关节创建 MotorController

    motor_controllers_.clear();
    motor_controllers_.reserve(num_joints);
    external_commands_.assign(num_joints, std::nullopt);

    for(size_t i = 0; i < num_joints; ++i) {

        // 直接从已填充的 params_ 中读取参数
        const double & kp = params_.Kp[i];
        const double & ki = params_.Ki[i];
        const double & kd = params_.Kd[i];
        const double & max_out = params_.MaxOut[i];
        const double & dead_band = params_.DeadBand[i];
        const double & integral_limit = params_.IntegralLimit[i];
        const double & coef_a = params_.CoefA[i];
        const double & coef_b = params_.CoefB[i];
        const double & front_feed = params_.front_feed[i];
        const double & friction_k = params_.friction_co[i];
        const double & friction_b = params_.static_friction[i];
        const double & velocity_state_cutoff_hz = params_.velocity_state_cutoff_hz[i];
        const bool & chainable = params_.chainable[i];
        const bool & derivative_only_on_measurement = params_.derivative_only_on_measurement[i];

        try {
            auto motor = std::make_shared<MotorController>(
                get_node(),
                params_.joint[i],
                command_topic,
                kp, ki, kd,
                max_out,
                integral_limit,
                dead_band,
                front_feed,
                coef_a,
                coef_b,
                friction_k,
                friction_b,
                velocity_state_cutoff_hz,
                derivative_only_on_measurement,
                params_.reference_timeout,
                chainable,
                debug_mode_
            );

            motor_controllers_.push_back(motor);

            RCLCPP_INFO(get_node()->get_logger(),
                "Created motor controller for joint: %s (chainable: %s)",
                params_.joint[i].c_str(), chainable ? "true" : "false");
        } catch(const std::exception & e) {
            RCLCPP_ERROR(get_node()->get_logger(),
                "Failed to create motor controller for joint %s: %s",
                params_.joint[i].c_str(), e.what());
            return controller_interface::CallbackReturn::ERROR;
        }
    }

    RCLCPP_INFO(get_node()->get_logger(), "Successfully configured %zu motor controllers",
      motor_controllers_.size());

    return controller_interface::CallbackReturn::SUCCESS;
}


}// namespace RM_hardware_interface
