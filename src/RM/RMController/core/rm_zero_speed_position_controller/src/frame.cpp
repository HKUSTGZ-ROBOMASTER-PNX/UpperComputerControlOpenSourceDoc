#include "rm_zero_speed_position_controller/rm_zero_speed_position_controller.hpp"

using CallbackReturn = controller_interface::CallbackReturn;
using namespace std::chrono_literals;

namespace RM_hardware_interface {

RMZeroSpeedPositionController::RMZeroSpeedPositionController():controller_interface::ChainableControllerInterface(){}

controller_interface::CallbackReturn RMZeroSpeedPositionController::on_init(){
    // Create parameter listener
    try{
        param_listener_ = std::make_shared<rm_zero_speed_position_controller::ParamListener>(get_node());
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(),"Could not initialize parameters: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    // Create watchdog (default construction as per repo pattern)
    watchdog_ = std::make_shared<Watchdog>(0.0);

    // Initialize command buffer (RT buffer for command topics)
    command_buffer_.initRT(rm_controller_interface::msg::PositionSpeedCommand());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration RMZeroSpeedPositionController::command_interface_configuration() const{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.push_back(params_.motor_name + "/" + params_.effort_command_name);
    return config;
}

controller_interface::InterfaceConfiguration RMZeroSpeedPositionController::state_interface_configuration() const{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    // Order expected: speed, position, effort
    config.names.push_back(params_.motor_name + "/" + params_.speed_state_name);
    config.names.push_back(params_.motor_name + "/" + params_.position_state_name);
    config.names.push_back(params_.motor_name + "/" + params_.effort_state_name);
    return config;
}

std::vector<hardware_interface::CommandInterface> RMZeroSpeedPositionController::on_export_reference_interfaces(){
    reference_interfaces_.resize(2, 0.0);
    std::vector<hardware_interface::CommandInterface> interfaces;
    auto ref_prefix = std::string(get_node()->get_name()) + "/" + params_.motor_name;
    interfaces.emplace_back(ref_prefix, "velocity", &reference_interfaces_[CHAINED_SPEED_COMMAND_INDEX]);
    interfaces.emplace_back(ref_prefix, "position", &reference_interfaces_[CHAINED_POSITION_COMMAND_INDEX]);
    return interfaces;
}

std::vector<hardware_interface::StateInterface> RMZeroSpeedPositionController::on_export_state_interfaces(){
    state_interfaces_values_.resize(3, 0.0);
    std::vector<hardware_interface::StateInterface> interfaces;
    auto state_prefix = std::string(get_node()->get_name()) + "/" + params_.motor_name;
    interfaces.emplace_back(state_prefix, "position", &state_interfaces_values_[EXPORTED_STATE_POSITION_INDEX]);
    interfaces.emplace_back(state_prefix, "velocity", &state_interfaces_values_[EXPORTED_STATE_VELOCITY_INDEX]);
    interfaces.emplace_back(state_prefix, "effort", &state_interfaces_values_[EXPORTED_STATE_EFFORT_INDEX]);
    return interfaces;
}

controller_interface::CallbackReturn RMZeroSpeedPositionController::on_cleanup(const rclcpp_lifecycle::State & previous_state){
    (void)previous_state;
    // Reset command buffer to a default command
    command_buffer_.writeFromNonRT(rm_controller_interface::msg::PositionSpeedCommand());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMZeroSpeedPositionController::on_configure(const rclcpp_lifecycle::State & previous_state){
    (void)previous_state;
    // Load parameters
    try{
        params_ = param_listener_->get_params();
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(),"Could not get parameters: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    // debug model
    if (params_.debug_mode) {
        RCLCPP_WARN(get_node()->get_logger(), "Debug mode enabled");
        debug_mode_ = true;
    }


    // Watchdog timeout handling
    reference_timeout_enabled_ = params_.reference_timeout > 0.0;
    watchdog_ = std::make_shared<Watchdog>(reference_timeout_enabled_ ? params_.reference_timeout : 1.0);

    // Position limits
    pos_max_ = params_.pos_max;
    pos_min_ = params_.pos_min;
    max_journey_ = 2.0 * M_PI;
    if (!std::isfinite(pos_min_) || !std::isfinite(pos_max_) || pos_min_ >= pos_max_) {
        RCLCPP_ERROR(get_node()->get_logger(), "Invalid position limits: min=%f max=%f", pos_min_, pos_max_);
        return CallbackReturn::ERROR;
    }

    // Initialize circle counter with the motor encoder cycle. Command limits remain separate.
    circle_counter_ = std::make_shared<CircleCounter>();

    if (params_.control_mode == "only_speed") {
        control_mode_ = ControlMode::ONLY_SPEED;
    } else if (params_.control_mode == "position_speed") {
        control_mode_ = ControlMode::POSITION_SPEED;
    } else {
        RCLCPP_ERROR(get_node()->get_logger(), "Invalid control_mode: %s", params_.control_mode.c_str());
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_node()->get_logger(), "Control mode: %s",
                control_mode_ == ControlMode::POSITION_SPEED ? "position_speed" : "only_speed");

    // Initialize position PID
    position_pid_ = std::make_shared<ZSPidController>();
    position_pid_->init(params_.pos_Kp, params_.pos_Ki, params_.pos_Kd,
                        params_.pos_MaxOut, params_.pos_Integral_Limit,
                        params_.pos_integral_segment_threshold, params_.pos_integral_segment_gain);

    // Initialize speed PID
    speed_pid_ = std::make_shared<ZSPidController>();
    speed_pid_->init(params_.vel_Kp, params_.vel_Ki, params_.vel_Kd,
                     params_.vel_MaxOut, params_.vel_Integral_Limit,
                     1.0, 1.0);

    // Chainable mode
    chainable_ = params_.chainable;

    // Build topic prefix and publishers
    auto node = get_node();
    auto motor_prefix = std::string("~/") + params_.motor_name;

    if(debug_mode_){
        motor_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/state/position", 1));
        motor_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/state/velocity", 1));
        motor_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/state/effort", 1));
        ref_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/ref/position", 1));
        ref_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/ref/velocity", 1));
        ref_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/ref/effort", 1));
        pos_pid_p_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/pos_pid_p", 1));
        pos_pid_i_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/pos_pid_i", 1));
        pos_pid_d_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/pos_pid_d", 1));
        pos_pid_output_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/pos_pid_output", 1));
        vel_pid_p_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/vel_pid_p", 1));
        vel_pid_i_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/vel_pid_i", 1));
        vel_pid_d_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/vel_pid_d", 1));
        vel_pid_output_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(node->create_publisher<std_msgs::msg::Float32>(motor_prefix + "/vel_pid_output", 1));

    }
    auto zero_state_topic = params_.is_zero_topic.empty() ? (motor_prefix + "/zero_state") : params_.is_zero_topic;
    zero_state_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>>(node->create_publisher<std_msgs::msg::Int8>(zero_state_topic, 1));

    // Subscriptions (non-chainable only)
    if (!chainable_) {
        command_subscriber_ = node->create_subscription<rm_controller_interface::msg::PositionSpeedCommand>(
            params_.command_topic, 1,
            std::bind(&RMZeroSpeedPositionController::position_speed_command_callback, this, std::placeholders::_1));
    }

    // Zero subscriptions
    auto zero_topic = params_.zero_topic.empty() ? "~/zero" : params_.zero_topic;
    zero_sub_ = node->create_subscription<std_msgs::msg::Bool>(zero_topic, 1,
        std::bind(&RMZeroSpeedPositionController::zero_sub_callback_, this, std::placeholders::_1));

    auto force_zero_topic = params_.force_zero_topic.empty() ? "~/force_zero" : params_.force_zero_topic;
    force_zero_sub_ = node->create_subscription<std_msgs::msg::Bool>(force_zero_topic, 1,
        std::bind(&RMZeroSpeedPositionController::force_zero_sub_callback_, this, std::placeholders::_1));

    // Auto zero on start
    if (params_.auto_zero_on_start) {
        zero_state_ = ZERO_STATE::ZERO_INPROGRESS;
        zero_start_time_ns_.store(node->now().nanoseconds(), std::memory_order_relaxed);
        zero_reach_limit_attempts_.store(0, std::memory_order_relaxed);
        zero_position_sample_initialized_.store(false, std::memory_order_relaxed);
    } else {
        zero_state_ = ZERO_STATE::ZERO_OK;
    }

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMZeroSpeedPositionController::on_activate(const rclcpp_lifecycle::State & previous_state){
    (void)previous_state;
    command_buffer_.writeFromNonRT(rm_controller_interface::msg::PositionSpeedCommand());
    command_received_.store(false, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
    watchdog_->reset();
    if (position_pid_) {
        position_pid_->reset();
    }
    if (speed_pid_) {
        speed_pid_->reset();
    }
    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMZeroSpeedPositionController::on_deactivate(const rclcpp_lifecycle::State & previous_state){
    (void)previous_state;
    command_buffer_.writeFromNonRT(rm_controller_interface::msg::PositionSpeedCommand());
    command_received_.store(false, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
    return CallbackReturn::SUCCESS;
}

bool RMZeroSpeedPositionController::on_set_chained_mode(bool chained_mode){
    chainable_ = chained_mode;
    return true;
}

controller_interface::return_type RMZeroSpeedPositionController::update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period){
    // Stub: real logic lives in update_and_write_commands
    (void)time;
    (void)period;
    return controller_interface::return_type::OK;
}

} // namespace RM_hardware_interface
