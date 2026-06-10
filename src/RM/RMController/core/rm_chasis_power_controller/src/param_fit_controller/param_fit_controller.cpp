#include "rm_chasis_power_controller/param_fit_controller.hpp"
#include "rm_chasis_power_controller/param_fit_controller_parameters.hpp"

namespace RM_hardware_interface {

controller_interface::CallbackReturn ParamFitController::on_init() {
    // 在on_init中提前读取参数，以便state/command_interface_configuration使用
    auto param_listener = std::make_shared<param_fit_controller::ParamListener>(get_node());
    auto params = param_listener->get_params();

    motor_name_ = params.motor_name;
    motor_position_state_name_ = params.motor_position_state_name.empty() ? 
        (motor_name_ + "/position") : params.motor_position_state_name;
    motor_velocity_state_name_ = params.motor_velocity_state_name.empty() ? 
        (motor_name_ + "/velocity") : params.motor_velocity_state_name;
    motor_effort_state_name_ = params.motor_effort_state_name.empty() ? 
        (motor_name_ + "/effort") : params.motor_effort_state_name;
    motor_power_state_name_ = params.motor_power_state_name.empty() ? 
        (motor_name_ + "/power") : params.motor_power_state_name;
    motor_effort_command_name_ = params.motor_effort_command_name.empty() ? 
        (motor_name_ + "/effort") : params.motor_effort_command_name;
    
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration ParamFitController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    // 命令接口顺序：[0] effort
    config.names.push_back(motor_effort_command_name_);
    return config;
}

controller_interface::InterfaceConfiguration ParamFitController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    // 状态接口顺序必须一致：[0] position [1] velocity [2] effort [3] power
    config.names.push_back(motor_position_state_name_);
    config.names.push_back(motor_velocity_state_name_);
    config.names.push_back(motor_effort_state_name_);
    config.names.push_back(motor_power_state_name_);
    return config;
}

controller_interface::CallbackReturn ParamFitController::on_cleanup(const rclcpp_lifecycle::State&) {
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ParamFitController::on_configure(const rclcpp_lifecycle::State&) {
    // 使用参数库读取剩余参数（接口相关的参数已在on_init中读取）
    auto param_listener = std::make_shared<param_fit_controller::ParamListener>(get_node());
    auto params = param_listener->get_params();
    
    sine_amplitude_ = params.sine_amplitude;
    sine_frequency_ = params.sine_frequency;
    sine_offset_ = params.sine_offset;
    rls_lambda_ = params.rls_lambda;
    rls_initial_p_ = params.rls_initial_p;
    initial_k1_ = params.initial_k1;
    initial_k2_ = params.initial_k2;
    initial_alpha_ = params.initial_alpha;
    export_ref_name_ = params.export_ref_name;
    
    // 检查 chainble 属性
    if (params.chainable) {
        set_chained_mode(true);
        chainable_ = true;
        RCLCPP_INFO(get_node()->get_logger(), "ParamFitController is set to chained mode.");
    }
    else{
        // 读取输入模式配置
        input_mode_ = static_cast<InputMode>(params.input_mode);
        chainable_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "ParamFitController input mode: %s",
            input_mode_ == InputMode::SINE_WAVE ? "SINE_WAVE" : "EXTERNAL_TOPIC");
    }

    torque_command_topic_name_ = params.torque_command_topic_name;

    // 初始化RLS拟合器
    rls_fitter_ = std::make_unique<RLSFitter>(rls_lambda_, rls_initial_p_);
    Eigen::Vector3d initial_params(initial_k1_, initial_k2_, initial_alpha_);
    rls_fitter_->reset(initial_params);

    // 创建实时发布器
    param_k1_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/param_k1", rclcpp::QoS(10)));
    param_k2_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/param_k2", rclcpp::QoS(10)));
    param_alpha_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/param_alpha", rclcpp::QoS(10)));
    fit_error_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/fit_error", rclcpp::QoS(10)));
    motor_velocity_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/motor_velocity", rclcpp::QoS(10)));
    motor_effort_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/motor_effort", rclcpp::QoS(10)));
    command_effort_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/command_effort", rclcpp::QoS(10)));
    power_measured_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/power_measured", rclcpp::QoS(10)));
    power_estimated_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/power_estimated", rclcpp::QoS(10)));
    mechanical_power_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/mechanical_power", rclcpp::QoS(10)));
    loss_power_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/loss_power", rclcpp::QoS(10)));

    // 创建层级化topic发布器
    state_velocity_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/" + motor_name_ + "/state/velocity", rclcpp::QoS(10)));
    ref_effort_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/" + motor_name_ + "/ref/effort", rclcpp::QoS(10)));
    state_effort_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
        get_node()->create_publisher<std_msgs::msg::Float32>("~/" + motor_name_ + "/state/effort", rclcpp::QoS(10)));

    // 创建清零服务
    reset_fit_service_ = get_node()->create_service<std_srvs::srv::Empty>(
        "~/reset_fit",
        std::bind(&ParamFitController::handle_reset_fit, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_node()->get_logger(), "ParamFitController configured successfully");
    RCLCPP_INFO(get_node()->get_logger(), "Motor name: %s", motor_name_.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Sine amplitude: %.3f, frequency: %.3f", sine_amplitude_, sine_frequency_);
    
    // 订阅外部力矩命令（如果使用外部Topic模式）
    if (!params.chainable && input_mode_ == InputMode::EXTERNAL_TOPIC) {
        torque_command_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float64>(
            torque_command_topic_name_,
            rclcpp::QoS(10),
            std::bind(&ParamFitController::torque_command_callback, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "External torque command mode: subscribing to %s", torque_command_topic_name_.c_str());
    } else {
        RCLCPP_INFO(get_node()->get_logger(), "Sine wave mode: generating sinusoidal torque commands");
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ParamFitController::on_activate(const rclcpp_lifecycle::State&) {
    // 验证接口数量
    if (state_interfaces_.size() < 4) {
        RCLCPP_ERROR(get_node()->get_logger(), 
                     "Expected 4 state interfaces (position, velocity, effort, power), got %zu", 
                     state_interfaces_.size());
        return controller_interface::CallbackReturn::ERROR;
    }
    
    if (command_interfaces_.size() < 1) {
        RCLCPP_ERROR(get_node()->get_logger(), 
                     "Expected at least 1 command interface (effort), got %zu", 
                     command_interfaces_.size());
        return controller_interface::CallbackReturn::ERROR;
    }

    // 初始化时间
    last_publish_time_ = get_node()->now();
    controller_start_time_ = get_node()->now();

    RCLCPP_INFO(get_node()->get_logger(), "ParamFitController activated successfully");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ParamFitController::on_deactivate(const rclcpp_lifecycle::State&) {
    return controller_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface> ParamFitController::on_export_reference_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    reference_interfaces_.resize(1);
    command_interfaces.push_back(
        hardware_interface::CommandInterface(get_name() + "/" + motor_name_, export_ref_name_, &reference_interfaces_[EXPORT_COMMAND_INTERFACE_SIZE])
    );
    return command_interfaces;

}
    

controller_interface::return_type ParamFitController::update_and_write_commands(const rclcpp::Time& time, const rclcpp::Duration&) {
    // 计算从启动以来的时间（秒）
    double elapsed_time = (time - controller_start_time_).seconds();

    // 获取当前电机状态 - 使用索引直接访问
    double omega = 0.0;
    double tau_state = 0.0;
    double power_measured = 0.0;
    
    // [1] velocity state
    const auto& velocity_optional = state_interfaces_[VELOCITY_STATE_INDEX].get_optional();
    if (velocity_optional.has_value()) {
        omega = velocity_optional.value();
    } else {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                             "Failed to read velocity");
        return controller_interface::return_type::OK;
    }

    // [2] effort state
    const auto& effort_optional = state_interfaces_[EFFORT_STATE_INDEX].get_optional();
    if (effort_optional.has_value()) {
        tau_state = effort_optional.value();
    } else {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                             "Failed to read effort");
        return controller_interface::return_type::OK;
    }

    // [3] power state
    const auto& power_optional = state_interfaces_[POWER_STATE_INDEX].get_optional();
    if (power_optional.has_value()) {
        power_measured = power_optional.value();
    } else {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                             "Failed to read power");
        power_measured = 0.0;
    }

    // 获取力矩命令（根据模式选择正弦波或外部输入）
    double tau_cmd = get_torque_command(elapsed_time);

    // 写入命令 - [0] effort command
    if (!command_interfaces_[EFFORT_COMMAND_INDEX].set_value(tau_cmd)) {
        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                             "Failed to write command to effort interface");
    }

    // RLS拟合更新
    // 拟合模型: P = k1*omega^2 + k2*tau_state^2 + alpha + omega*tau_state
    // 改写为线性形式: (P - omega*tau_state) = k1*omega^2 + k2*tau_state^2 + alpha
    double omega_sq = omega * omega;
    double tau_state_sq = tau_state * tau_state;
    double mechanical_power = omega * tau_state;  // 机械功率输出
    double loss_power = power_measured - mechanical_power;  // 损耗功率

    Eigen::Vector3d phi(omega_sq, tau_state_sq, 1.0);
    rls_fitter_->update(phi, loss_power);

    // 计算预估功率
    double power_estimated = estimate_power(omega, tau_state);

    // 每次update都发布结果（无条件）
    if (param_k1_publisher_ && param_k1_publisher_->trylock()) {
        param_k1_publisher_->msg_.data = static_cast<float>(rls_fitter_->get_k1());
        param_k1_publisher_->unlockAndPublish();
    }
    if (param_k2_publisher_ && param_k2_publisher_->trylock()) {
        param_k2_publisher_->msg_.data = static_cast<float>(rls_fitter_->get_k2());
        param_k2_publisher_->unlockAndPublish();
    }
    if (param_alpha_publisher_ && param_alpha_publisher_->trylock()) {
        param_alpha_publisher_->msg_.data = static_cast<float>(rls_fitter_->get_alpha());
        param_alpha_publisher_->unlockAndPublish();
    }
    if (fit_error_publisher_ && fit_error_publisher_->trylock()) {
        fit_error_publisher_->msg_.data = static_cast<float>(rls_fitter_->get_last_error());
        fit_error_publisher_->unlockAndPublish();
    }
    if (motor_velocity_publisher_ && motor_velocity_publisher_->trylock()) {
        motor_velocity_publisher_->msg_.data = static_cast<float>(omega);
        motor_velocity_publisher_->unlockAndPublish();
    }
    if (motor_effort_publisher_ && motor_effort_publisher_->trylock()) {
        motor_effort_publisher_->msg_.data = static_cast<float>(tau_state);
        motor_effort_publisher_->unlockAndPublish();
    }
    if (command_effort_publisher_ && command_effort_publisher_->trylock()) {
        command_effort_publisher_->msg_.data = static_cast<float>(tau_cmd);
        command_effort_publisher_->unlockAndPublish();
    }
    if (power_measured_publisher_ && power_measured_publisher_->trylock()) {
        power_measured_publisher_->msg_.data = static_cast<float>(power_measured);
        power_measured_publisher_->unlockAndPublish();
    }
    if (power_estimated_publisher_ && power_estimated_publisher_->trylock()) {
        power_estimated_publisher_->msg_.data = static_cast<float>(power_estimated);
        power_estimated_publisher_->unlockAndPublish();
    }
    if (mechanical_power_publisher_ && mechanical_power_publisher_->trylock()) {
        mechanical_power_publisher_->msg_.data = static_cast<float>(mechanical_power);
        mechanical_power_publisher_->unlockAndPublish();
    }
    if (loss_power_publisher_ && loss_power_publisher_->trylock()) {
        loss_power_publisher_->msg_.data = static_cast<float>(loss_power);
        loss_power_publisher_->unlockAndPublish();
    }

    // 发布层级化topic
    if (state_velocity_publisher_ && state_velocity_publisher_->trylock()) {
        state_velocity_publisher_->msg_.data = static_cast<float>(omega);
        state_velocity_publisher_->unlockAndPublish();
    }
    if (ref_effort_publisher_ && ref_effort_publisher_->trylock()) {
        ref_effort_publisher_->msg_.data = static_cast<float>(tau_cmd);
        ref_effort_publisher_->unlockAndPublish();
    }
    if (state_effort_publisher_ && state_effort_publisher_->trylock()) {
        state_effort_publisher_->msg_.data = static_cast<float>(tau_state);
        state_effort_publisher_->unlockAndPublish();
    }

    return controller_interface::return_type::OK;
}

void ParamFitController::handle_reset_fit(
    const std::shared_ptr<std_srvs::srv::Empty::Request>,
    std::shared_ptr<std_srvs::srv::Empty::Response>) {
    
    Eigen::Vector3d initial_params(initial_k1_, initial_k2_, initial_alpha_);
    rls_fitter_->reset(initial_params);
    
    controller_start_time_ = get_node()->now();
    
    RCLCPP_INFO(get_node()->get_logger(), "ParamFitController reset: parameters reset to initial values");
}

double ParamFitController::compute_sine_command(double elapsed_time) {
    double phase = 2.0 * M_PI * sine_frequency_ * elapsed_time;
    return sine_amplitude_ * std::sin(phase) + sine_offset_;
}

double ParamFitController::get_torque_command(double elapsed_time) {

    if(chainable_){
        return reference_interfaces_[EXPORT_COMMAND_INTERFACE_SIZE];
    }

    if (input_mode_ == InputMode::EXTERNAL_TOPIC) {
        return external_torque_command_.load();
    } else {
        return compute_sine_command(elapsed_time);
    }
}

void ParamFitController::torque_command_callback(const std_msgs::msg::Float64::SharedPtr msg) {
    external_torque_command_.store(msg->data);
}

double ParamFitController::estimate_power(double omega, double tau_state) {
    double k1 = rls_fitter_->get_k1();
    double k2 = rls_fitter_->get_k2();
    double alpha = rls_fitter_->get_alpha();
    
    return k1 * omega * omega + k2 * tau_state * tau_state + alpha + omega * tau_state;
}

}  // namespace RM_hardware_interface

// 导出插件
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::ParamFitController, controller_interface::ChainableControllerInterface)
