#include "rm_differential_effort_controller/rm_differential_effort_controller.hpp"
namespace RM_hardware_interface{

RMDifferentialEffortController::RMDifferentialEffortController():controller_interface::ChainableControllerInterface(){}

controller_interface::CallbackReturn RMDifferentialEffortController::on_init(){

    // 创建参数监听器
    try{
        param_listener_ = std::make_shared<rm_differential_effort_controller::ParamListener>(get_node());
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to create ParamListener: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    // 初始化命令缓存，避免实时循环里使用动态分配对象
    command_buffer_.initRT(rm_controller_interface::msg::EndDifferentialEffortCommand());
    command_received_.store(false, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);

    RCLCPP_INFO(get_node()->get_logger(), "RMDifferentialEffortController initialized");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration RMDifferentialEffortController::command_interface_configuration() const{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    // 电机的 command
    config.names.push_back(params_.motor_left_command_effort);
    config.names.push_back(params_.motor_right_command_effort);
    return config;
}

controller_interface::InterfaceConfiguration RMDifferentialEffortController::state_interface_configuration() const{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    // motor state: effort, position, velocity
    config.names.push_back(params_.motor_left_state_position);
    config.names.push_back(params_.motor_left_state_velocity);
    config.names.push_back(params_.motor_left_state_effort);
    config.names.push_back(params_.motor_right_state_position);
    config.names.push_back(params_.motor_right_state_velocity);
    config.names.push_back(params_.motor_right_state_effort);
    return config;
}

std::vector<hardware_interface::CommandInterface> RMDifferentialEffortController::on_export_reference_interfaces(){
    std::vector<hardware_interface::CommandInterface> ifaces;
    reference_interfaces_.resize(2, 0.0);

    ifaces.push_back(hardware_interface::CommandInterface(std::string(get_node()->get_name()) + "/" + params_.pitch_joint, "effort", &reference_interfaces_[EXPORT_PITCH_COMMAND_EFFORT_INDEX_]));
    ifaces.push_back(hardware_interface::CommandInterface(std::string(get_node()->get_name()) + "/" + params_.roll_joint, "effort", &reference_interfaces_[EXPORT_ROLL_COMMAND_EFFORT_INDEX_]));
    
    return ifaces;
}

std::vector<hardware_interface::StateInterface> RMDifferentialEffortController::on_export_state_interfaces(){
    std::vector<hardware_interface::StateInterface> ifaces;
    state_interfaces_values_.resize(6, 0.0);

    ifaces.push_back(hardware_interface::StateInterface(std::string(get_node()->get_name()) + "/" + params_.roll_joint, "velocity", &state_interfaces_values_[EXPORT_ROLL_STATE_VELOCITY_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(std::string(get_node()->get_name()) + "/" + params_.roll_joint, "position", &state_interfaces_values_[EXPORT_ROLL_STATE_POSITION_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(std::string(get_node()->get_name()) + "/" + params_.roll_joint, "effort", &state_interfaces_values_[EXPORT_ROLL_STATE_EFFORT_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(std::string(get_node()->get_name()) + "/" + params_.pitch_joint, "velocity", &state_interfaces_values_[EXPORT_PITCH_STATE_VELOCITY_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(std::string(get_node()->get_name()) + "/" + params_.pitch_joint, "position", &state_interfaces_values_[EXPORT_PITCH_STATE_POSITION_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(std::string(get_node()->get_name()) + "/" + params_.pitch_joint, "effort", &state_interfaces_values_[EXPORT_PITCH_STATE_EFFORT_INDEX_]));
    
    return ifaces;
}

controller_interface::CallbackReturn RMDifferentialEffortController::on_cleanup(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "Cleaning up from %s", previous_state.label().c_str());
    // reset internal state
    zero_state_.store(ZERO_STATE::ZERO_FAIL);
    command_received_.store(false, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMDifferentialEffortController::on_configure(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "Configuring RMDifferentialEffortController from %s", previous_state.label().c_str());

    try{
        params_ = param_listener_->get_params();
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(), "Could not get parameters: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    if(params_.chainable){
        chainable_ = true;
        RCLCPP_INFO(get_node()->get_logger(), "Chainable mode is enabled.");
    }
    else{
        chainable_ = false;
        // 订阅 command 话题

        // 构造command_topic
        if(params_.command_topic.empty()){
            params_.command_topic = std::string(this->get_node()->get_name()) + "/command";
        }

        command_sub_ = get_node()->create_subscription<rm_controller_interface::msg::EndDifferentialEffortCommand>(params_.command_topic, 1,
            std::bind(&RMDifferentialEffortController::command_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to command topic: %s", params_.command_topic.c_str());
        RCLCPP_INFO(get_node()->get_logger(), "Chainable mode is disabled.");
    }
    set_chained_mode(chainable_);

    // debug_mode
    debug_mode_ = params_.debug_mode;
    RCLCPP_INFO(get_node()->get_logger(), "Debug mode: %s", debug_mode_ ? "ON" : "OFF");

    // inverse_pitch_
    inverse_pitch_ = params_.pitch_joint_inverse;
    RCLCPP_INFO(get_node()->get_logger(), "Pitch joint inverse: %s", inverse_pitch_ ? "TRUE" : "FALSE");

    // inverse_roll_
    inverse_roll_ = params_.roll_joint_inverse;
    RCLCPP_INFO(get_node()->get_logger(), "Roll joint inverse: %s", inverse_roll_ ? "TRUE" : "FALSE");

    // zero_effort_
    zero_left_effort_ = params_.zero_effort_left_motor;
    zero_right_effort_ = params_.zero_effort_right_motor;
    RCLCPP_INFO(get_node()->get_logger(), "Zero effort for left motor set to: %.3f", zero_left_effort_);
    RCLCPP_INFO(get_node()->get_logger(), "Zero effort for right motor set to: %.3f", zero_right_effort_);

    max_motor_effort_command_ = params_.max_motor_effort_command;
    RCLCPP_INFO(
        get_node()->get_logger(),
        "Motor effort command limit: %.3f (<=0 means disabled)",
        max_motor_effort_command_);

    // 初始化 watchdog
    watchdog_ = std::make_shared<RM_hardware_interface::Watchdog>(params_.time_out);
    RCLCPP_INFO(get_node()->get_logger(), "Watchdog timeout set to: %.3f seconds", params_.time_out);

    // initialize counters
    motor_left_circle_counter_ = std::make_shared<CircleCounter>(params_.maximum_rotational_range);
    motor_right_circle_counter_ = std::make_shared<CircleCounter>(params_.maximum_rotational_range);
    RCLCPP_INFO(get_node()->get_logger(), "Circle counters initialized with maximum rotational range: %.3f rad", params_.maximum_rotational_range);

    // torque_transfer_coefficient_
    pitch_joint_torque_transfer_coefficient_ = params_.pitch_joint_torque_transfer_coefficient;
    roll_joint_torque_transfer_coefficient_ = params_.roll_joint_torque_transfer_coefficient;
    RCLCPP_INFO(get_node()->get_logger(), "Pitch joint torque transfer coefficient: %.3f", pitch_joint_torque_transfer_coefficient_);
    RCLCPP_INFO(get_node()->get_logger(), "Roll joint torque transfer coefficient: %.3f", roll_joint_torque_transfer_coefficient_);

    // zero topics
    if(params_.zero_topic.empty()){
        zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(std::string(this->get_node()->get_name()) + "/zero", 1,
            std::bind(&RMDifferentialEffortController::zero_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to zero topic: %s", (std::string(this->get_node()->get_name()) + "/zero").c_str());
    }
    else{
        zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(params_.zero_topic, 1,
            std::bind(&RMDifferentialEffortController::zero_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to zero topic: %s", params_.zero_topic.c_str());
    }

    if(!params_.force_zero_topic.empty()){
        force_zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(params_.force_zero_topic, 1,
            std::bind(&RMDifferentialEffortController::force_zero_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to force zero topic: %s", params_.force_zero_topic.c_str());
    }
    else{
        force_zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(std::string(this->get_node()->get_name()) + "/force_zero", 1,
            std::bind(&RMDifferentialEffortController::force_zero_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to force zero topic: %s", (std::string(this->get_node()->get_name()) + "/force_zero").c_str());
    }

    // publishers

    std::string is_zero_pub_topic_ = "";

    if(params_.is_zero_topic.empty()){
        is_zero_pub_topic_ = std::string(this->get_node()->get_name()) + "/is_zero";
    }
    else{
        is_zero_pub_topic_ = params_.is_zero_topic;
    }
    zero_state_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>>(get_node()->create_publisher<std_msgs::msg::Int8>(is_zero_pub_topic_, 1));

    // store zero parameters
    zero_pitch_position_ = params_.zero_pitch_position;
    zero_roll_position_ = params_.zero_roll_position;
    gear_ratio_ = params_.gear_ratio;
    // stable_velocity_command_ = params_.stable_velocity_command;

    // 检查参数是否合理
    if(gear_ratio_ <= 0.0){
        RCLCPP_ERROR(get_node()->get_logger(), "Gear ratio must be positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!std::isfinite(gear_ratio_)){
        RCLCPP_ERROR(get_node()->get_logger(), "Gear ratio must be finite.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(params_.maximum_rotational_range <= 0.0 || !std::isfinite(params_.maximum_rotational_range)){
        RCLCPP_ERROR(get_node()->get_logger(), "Maximum rotational range must be finite and positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!std::isfinite(pitch_joint_torque_transfer_coefficient_) ||
       std::abs(pitch_joint_torque_transfer_coefficient_) < 1e-6){
        RCLCPP_ERROR(get_node()->get_logger(), "Pitch torque transfer coefficient must be finite and non-zero.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!std::isfinite(roll_joint_torque_transfer_coefficient_) ||
       std::abs(roll_joint_torque_transfer_coefficient_) < 1e-6){
        RCLCPP_ERROR(get_node()->get_logger(), "Roll torque transfer coefficient must be finite and non-zero.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!std::isfinite(zero_left_effort_) || !std::isfinite(zero_right_effort_)){
        RCLCPP_ERROR(get_node()->get_logger(), "Zero efforts must be finite.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(params_.zero_timeout <= 0.0 || !std::isfinite(params_.zero_timeout)){
        RCLCPP_ERROR(get_node()->get_logger(), "zero_timeout must be finite and positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(params_.zero_position_tolerance < 0.0 || !std::isfinite(params_.zero_position_tolerance)){
        RCLCPP_ERROR(get_node()->get_logger(), "zero_position_tolerance must be finite and non-negative.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(params_.zero_effort_threshold < 0.0 || !std::isfinite(params_.zero_effort_threshold)){
        RCLCPP_ERROR(get_node()->get_logger(), "zero_effort_threshold must be finite and non-negative.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(params_.zero_stable_count <= 0){
        RCLCPP_ERROR(get_node()->get_logger(), "zero_stable_count must be positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(params_.time_out <= 0.0 || !std::isfinite(params_.time_out)){
        RCLCPP_ERROR(get_node()->get_logger(), "time_out must be finite and positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(!std::isfinite(max_motor_effort_command_)){
        RCLCPP_ERROR(get_node()->get_logger(), "max_motor_effort_command must be finite.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if(max_motor_effort_command_ < 0.0){
        RCLCPP_ERROR(get_node()->get_logger(), "max_motor_effort_command must be non-negative.");
        return controller_interface::CallbackReturn::ERROR;
    }

    if(params_.auto_zero_on_start){
        {
            std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
            zero_state_.store(ZERO_STATE::ZERO_INPROGRESS);
            zero_reach_limit_attempts_ = 0;
            zero_start_time_ = this->get_node()->get_clock()->now();
        }
        RCLCPP_INFO(get_node()->get_logger(), "Auto zero on start is enabled, starting zeroing procedure");
    }
    else{
        zero_state_.store(ZERO_STATE::ZERO_FAIL);
        RCLCPP_INFO(get_node()->get_logger(), "Auto zero on start is disabled, controller will not work until zeroed");
    }
    

    // 输出以上的参数
    RCLCPP_INFO(get_node()->get_logger(), "Zero pitch position: %f rad", zero_pitch_position_);
    RCLCPP_INFO(get_node()->get_logger(), "Zero roll position: %f rad", zero_roll_position_);
    RCLCPP_INFO(get_node()->get_logger(), "Gear ratio: %f", gear_ratio_);
    // RCLCPP_INFO(get_node()->get_logger(), "Stable velocity command: %f rad/s", stable_velocity_command_);
    // 输出topic
    RCLCPP_INFO(get_node()->get_logger(), "Zero topic: %s", zero_sub_->get_topic_name());
    RCLCPP_INFO(get_node()->get_logger(), "Force zero topic: %s", force_zero_sub_->get_topic_name());
    RCLCPP_INFO(get_node()->get_logger(), "Is zero topic: %s", is_zero_pub_topic_.c_str());

    // Resolve motor interface names: prefer explicit overrides, otherwise infer from motor name
    auto infer = [&](const std::string & motor, const std::string & suffix){
        return motor + "/" + suffix;
    };

    params_.motor_left_state_position = params_.motor_left_state_position.empty() ?
        infer(params_.motor_left, "position") : params_.motor_left_state_position;
    params_.motor_left_state_velocity = params_.motor_left_state_velocity.empty() ?
        infer(params_.motor_left, "velocity") : params_.motor_left_state_velocity;
    params_.motor_left_state_effort = params_.motor_left_state_effort.empty() ?
        infer(params_.motor_left, "effort") : params_.motor_left_state_effort;
    params_.motor_left_command_effort = params_.motor_left_command_effort.empty() ?
        infer(params_.motor_left, "effort") : params_.motor_left_command_effort;
    params_.motor_right_state_position = params_.motor_right_state_position.empty() ?
        infer(params_.motor_right, "position") : params_.motor_right_state_position;
    params_.motor_right_state_velocity = params_.motor_right_state_velocity.empty() ?
        infer(params_.motor_right, "velocity") : params_.motor_right_state_velocity;
    params_.motor_right_state_effort = params_.motor_right_state_effort.empty() ?
        infer(params_.motor_right, "effort") : params_.motor_right_state_effort;
    params_.motor_right_command_effort = params_.motor_right_command_effort.empty() ?
        infer(params_.motor_right, "effort") : params_.motor_right_command_effort;

    // 输出所有的这些name
    RCLCPP_INFO(get_node()->get_logger(), "Motor left state position interface: %s", params_.motor_left_state_position.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Motor left state velocity interface: %s", params_.motor_left_state_velocity.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Motor left state effort interface: %s", params_.motor_left_state_effort.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Motor left command effort interface: %s", params_.motor_left_command_effort.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Motor right state position interface: %s", params_.motor_right_state_position.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Motor right state velocity interface: %s", params_.motor_right_state_velocity.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Motor right state effort interface: %s", params_.motor_right_state_effort.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Motor right command effort interface: %s", params_.motor_right_command_effort.c_str());

    // publishers
    if(debug_mode_){
        try{
            const std::string & controller_name = std::string(this->get_node()->get_name());
            debug_time_loop_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/time_loop", 1));
            debug_callinterval_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/call_interval", 1));

            debug_motor_left_command_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_left + "/ref" + "/effort", 1));
            debug_motor_right_command_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_right + "/ref" + "/effort", 1));
            debug_motor_left_state_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_left + "/state" + "/effort", 1));
            debug_motor_right_state_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_right + "/state" + "/effort", 1));
            debug_motor_left_state_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_left + "/state" + "/velocity", 1));
            debug_motor_right_state_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_right + "/state" + "/velocity", 1));
            debug_motor_left_state_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_left + "/state" + "/position", 1));
            debug_motor_right_state_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_right + "/state" + "/position", 1));
            debug_motor_left_state_expand_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_left + "/state" + "/expand_position", 1));
            debug_motor_right_state_expand_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/"  + params_.motor_right + "/state" + "/expand_position", 1));

            debug_pitch_command_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_joint + "/ref" + "/effort", 1));
            debug_pitch_state_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_joint + "/state" + "/effort", 1));
            debug_pitch_state_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_joint + "/state" + "/velocity", 1));
            debug_pitch_state_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_joint + "/state" + "/position", 1));
            debug_roll_command_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_joint + "/ref" + "/effort", 1));
            debug_roll_state_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_joint + "/state" + "/velocity", 1));
            debug_roll_state_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_joint + "/state" + "/position", 1));
            debug_roll_state_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_joint + "/state" + "/effort", 1));

            RCLCPP_INFO(get_node()->get_logger(), "Debug publishers created.");
        }
        catch(const std::exception & e){
            RCLCPP_ERROR(get_node()->get_logger(), "Failed to create publishers: %s", e.what());
            return controller_interface::CallbackReturn::ERROR;
        }
    }

    RCLCPP_INFO(get_node()->get_logger(), "Configured RMDifferentialEffortController");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMDifferentialEffortController::on_activate(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "Activating RMDifferentialEffortController, previous state: %s", previous_state.label().c_str());
    enter_post_zero_hold_();
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMDifferentialEffortController::on_deactivate(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "Deactivating RMDifferentialEffortController, from state: %s", previous_state.label().c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type RMDifferentialEffortController::update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period){
    // no topic-based refs yet
    (void)time;
    (void)period;
    return controller_interface::return_type::OK;
}

bool RMDifferentialEffortController::on_set_chained_mode(bool chained_mode){
    chainable_ = chained_mode;
    return true;
}

} // namespace RM_hardware_interface
