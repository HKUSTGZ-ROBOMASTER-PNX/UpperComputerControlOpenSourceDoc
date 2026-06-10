#include "rm_half_differential_effort_controller/rm_half_differential_effort_controller.hpp"

namespace RM_hardware_interface {

RMHalfDifferentialEffortController::RMHalfDifferentialEffortController()
    : controller_interface::ChainableControllerInterface() {}

controller_interface::CallbackReturn RMHalfDifferentialEffortController::on_init() {
    try {
        param_listener_ = std::make_shared<rm_half_differential_effort_controller::ParamListener>(get_node());
    } catch (const std::exception & e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to create ParamListener: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    command_buffer_.initRT(rm_controller_interface::msg::EndDifferentialEffortCommand());
    command_received_.store(false, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);

    RCLCPP_INFO(get_node()->get_logger(), "RMHalfDifferentialEffortController initialized");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration RMHalfDifferentialEffortController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.push_back(params_.roll_motor_command_effort);
    config.names.push_back(params_.pitch_motor_command_effort);
    return config;
}

controller_interface::InterfaceConfiguration RMHalfDifferentialEffortController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.push_back(params_.roll_motor_state_position);
    config.names.push_back(params_.roll_motor_state_velocity);
    config.names.push_back(params_.roll_motor_state_effort);
    config.names.push_back(params_.pitch_motor_state_position);
    config.names.push_back(params_.pitch_motor_state_velocity);
    config.names.push_back(params_.pitch_motor_state_effort);
    return config;
}

std::vector<hardware_interface::CommandInterface> RMHalfDifferentialEffortController::on_export_reference_interfaces() {
    std::vector<hardware_interface::CommandInterface> ifaces;
    reference_interfaces_.resize(2, 0.0);

    ifaces.push_back(hardware_interface::CommandInterface(
        std::string(get_node()->get_name()) + "/" + params_.roll_joint, "effort", &reference_interfaces_[EXPORT_ROLL_COMMAND_EFFORT_INDEX_]));
    ifaces.push_back(hardware_interface::CommandInterface(
        std::string(get_node()->get_name()) + "/" + params_.pitch_joint, "effort", &reference_interfaces_[EXPORT_PITCH_COMMAND_EFFORT_INDEX_]));

    return ifaces;
}

std::vector<hardware_interface::StateInterface> RMHalfDifferentialEffortController::on_export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> ifaces;
    state_interfaces_values_.resize(6, 0.0);

    ifaces.push_back(hardware_interface::StateInterface(
        std::string(get_node()->get_name()) + "/" + params_.roll_joint, "position", &state_interfaces_values_[EXPORT_ROLL_STATE_POSITION_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(
        std::string(get_node()->get_name()) + "/" + params_.roll_joint, "velocity", &state_interfaces_values_[EXPORT_ROLL_STATE_VELOCITY_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(
        std::string(get_node()->get_name()) + "/" + params_.roll_joint, "effort", &state_interfaces_values_[EXPORT_ROLL_STATE_EFFORT_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(
        std::string(get_node()->get_name()) + "/" + params_.pitch_joint, "position", &state_interfaces_values_[EXPORT_PITCH_STATE_POSITION_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(
        std::string(get_node()->get_name()) + "/" + params_.pitch_joint, "velocity", &state_interfaces_values_[EXPORT_PITCH_STATE_VELOCITY_INDEX_]));
    ifaces.push_back(hardware_interface::StateInterface(
        std::string(get_node()->get_name()) + "/" + params_.pitch_joint, "effort", &state_interfaces_values_[EXPORT_PITCH_STATE_EFFORT_INDEX_]));

    return ifaces;
}

controller_interface::CallbackReturn RMHalfDifferentialEffortController::on_cleanup(const rclcpp_lifecycle::State & previous_state) {
    RCLCPP_INFO(get_node()->get_logger(), "Cleaning up from %s", previous_state.label().c_str());
    subscription_refresh_timer_.reset();
    zero_state_has_subscribers_cache_.store(false, std::memory_order_relaxed);
    zero_state_.store(ZERO_STATE::ZERO_FAIL);
    command_received_.store(false, std::memory_order_relaxed);
    wait_for_fresh_command_after_zero_.store(false, std::memory_order_relaxed);
    reset_velocity_filters_();
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMHalfDifferentialEffortController::on_configure(const rclcpp_lifecycle::State & previous_state) {
    RCLCPP_INFO(get_node()->get_logger(), "Configuring RMHalfDifferentialEffortController from %s", previous_state.label().c_str());

    try {
        params_ = param_listener_->get_params();
    } catch (const std::exception & e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Could not get parameters: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    if (params_.chainable) {
        chainable_ = true;
        RCLCPP_INFO(get_node()->get_logger(), "Chainable mode is enabled.");
    } else {
        chainable_ = false;
        if (params_.command_topic.empty()) {
            params_.command_topic = std::string(this->get_node()->get_name()) + "/command";
        }

        command_sub_ = get_node()->create_subscription<rm_controller_interface::msg::EndDifferentialEffortCommand>(
            params_.command_topic, 1,
            std::bind(&RMHalfDifferentialEffortController::command_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to command topic: %s", params_.command_topic.c_str());
        RCLCPP_INFO(get_node()->get_logger(), "Chainable mode is disabled.");
    }
    set_chained_mode(chainable_);

    debug_mode_ = params_.debug_mode;
    RCLCPP_INFO(get_node()->get_logger(), "Debug mode: %s", debug_mode_ ? "ON" : "OFF");

    inverse_roll_ = params_.roll_joint_inverse;
    RCLCPP_INFO(get_node()->get_logger(), "Roll joint inverse: %s", inverse_roll_ ? "TRUE" : "FALSE");

    inverse_pitch_ = params_.pitch_joint_inverse;
    RCLCPP_INFO(get_node()->get_logger(), "Pitch joint inverse: %s", inverse_pitch_ ? "TRUE" : "FALSE");

    zero_effort_roll_motor_ = params_.zero_effort_roll_motor;
    zero_effort_pitch_motor_ = params_.zero_effort_pitch_motor;
    RCLCPP_INFO(get_node()->get_logger(), "Zero effort for roll motor set to: %.3f", zero_effort_roll_motor_);
    RCLCPP_INFO(get_node()->get_logger(), "Zero effort for pitch motor set to: %.3f", zero_effort_pitch_motor_);

    zero_enable_check_enabled_ = params_.zero_enable_check_enabled;
    zero_roll_motor_enable_effort_threshold_ = params_.zero_roll_motor_enable_effort_threshold;
    zero_pitch_motor_enable_effort_threshold_ = params_.zero_pitch_motor_enable_effort_threshold;
    RCLCPP_INFO(get_node()->get_logger(), "Zero enable check: %s", zero_enable_check_enabled_ ? "ENABLED" : "DISABLED");
    RCLCPP_INFO(get_node()->get_logger(), "Roll motor enable effort threshold: %.3f", zero_roll_motor_enable_effort_threshold_);
    RCLCPP_INFO(get_node()->get_logger(), "Pitch motor enable effort threshold: %.3f", zero_pitch_motor_enable_effort_threshold_);

    max_roll_motor_effort_command_ = params_.max_roll_motor_effort_command;
    max_pitch_motor_effort_command_ = params_.max_pitch_motor_effort_command;
    RCLCPP_INFO(get_node()->get_logger(), "Roll motor effort command limit: %.3f (<=0 means disabled)", max_roll_motor_effort_command_);
    RCLCPP_INFO(get_node()->get_logger(), "Pitch motor effort command limit: %.3f (<=0 means disabled)", max_pitch_motor_effort_command_);

    roll_motor_state_velocity_low_pass_coefficient_ = params_.roll_motor_state_velocity_low_pass_coefficient;
    pitch_motor_state_velocity_low_pass_coefficient_ = params_.pitch_motor_state_velocity_low_pass_coefficient;
    RCLCPP_INFO(
        get_node()->get_logger(),
        "Roll motor velocity low-pass coefficient: %.3f",
        roll_motor_state_velocity_low_pass_coefficient_);
    RCLCPP_INFO(
        get_node()->get_logger(),
        "Pitch motor velocity low-pass coefficient: %.3f",
        pitch_motor_state_velocity_low_pass_coefficient_);

    watchdog_ = std::make_shared<RM_hardware_interface::Watchdog>(params_.time_out);
    RCLCPP_INFO(get_node()->get_logger(), "Watchdog timeout set to: %.3f seconds", params_.time_out);

    roll_motor_circle_counter_ = std::make_shared<CircleCounter>(params_.maximum_rotational_range);
    pitch_motor_circle_counter_ = std::make_shared<CircleCounter>(params_.maximum_rotational_range);
    RCLCPP_INFO(get_node()->get_logger(), "Circle counters initialized with maximum rotational range: %.3f rad", params_.maximum_rotational_range);

    roll_joint_torque_transfer_coefficient_ = params_.roll_joint_torque_transfer_coefficient;
    pitch_joint_torque_transfer_coefficient_ = params_.pitch_joint_torque_transfer_coefficient;
    RCLCPP_INFO(get_node()->get_logger(), "Roll joint torque transfer coefficient: %.3f", roll_joint_torque_transfer_coefficient_);
    RCLCPP_INFO(get_node()->get_logger(), "Pitch joint torque transfer coefficient: %.3f", pitch_joint_torque_transfer_coefficient_);

    k_roll_ = params_.k_roll;
    k_pitch_ = params_.k_pitch;
    k_pitch_roll_radius_ = params_.k_pitch_roll_radius;
    RCLCPP_INFO(get_node()->get_logger(), "k_roll: %.3f", k_roll_);
    RCLCPP_INFO(get_node()->get_logger(), "k_pitch: %.3f", k_pitch_);
    RCLCPP_INFO(get_node()->get_logger(), "k_pitch_roll_radius: %.3f", k_pitch_roll_radius_);

    if (params_.zero_topic.empty()) {
        zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
            std::string(this->get_node()->get_name()) + "/zero", 1,
            std::bind(&RMHalfDifferentialEffortController::zero_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to zero topic: %s", (std::string(this->get_node()->get_name()) + "/zero").c_str());
    } else {
        zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
            params_.zero_topic, 1,
            std::bind(&RMHalfDifferentialEffortController::zero_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to zero topic: %s", params_.zero_topic.c_str());
    }

    if (params_.force_zero_topic.empty()) {
        force_zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
            std::string(this->get_node()->get_name()) + "/force_zero", 1,
            std::bind(&RMHalfDifferentialEffortController::force_zero_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to force zero topic: %s", (std::string(this->get_node()->get_name()) + "/force_zero").c_str());
    } else {
        force_zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
            params_.force_zero_topic, 1,
            std::bind(&RMHalfDifferentialEffortController::force_zero_sub_callback_, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Subscribed to force zero topic: %s", params_.force_zero_topic.c_str());
    }

    std::string is_zero_pub_topic;
    if (params_.is_zero_topic.empty() || params_.is_zero_topic == "~/is_zero") {
        is_zero_pub_topic = std::string(this->get_node()->get_name()) + "/is_zero";
    } else {
        is_zero_pub_topic = params_.is_zero_topic;
    }
    zero_state_raw_pub_ = get_node()->create_publisher<std_msgs::msg::Int8>(is_zero_pub_topic, 1);
    zero_state_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>>(
        zero_state_raw_pub_);
    RCLCPP_INFO(get_node()->get_logger(), "Publishing zero state to: %s", is_zero_pub_topic.c_str());

    zero_roll_position_ = params_.zero_roll_position;
    zero_pitch_position_ = params_.zero_pitch_position;
    RCLCPP_INFO(get_node()->get_logger(), "Zero roll position: %f rad", zero_roll_position_);
    RCLCPP_INFO(get_node()->get_logger(), "Zero pitch position: %f rad", zero_pitch_position_);

    // Validate parameters
    if (k_roll_ <= 0.0 || !std::isfinite(k_roll_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "k_roll must be finite and positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (k_pitch_ <= 0.0 || !std::isfinite(k_pitch_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "k_pitch must be finite and positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (k_pitch_roll_radius_ < 0.0 || !std::isfinite(k_pitch_roll_radius_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "k_pitch_roll_radius must be finite and non-negative.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (params_.maximum_rotational_range <= 0.0 || !std::isfinite(params_.maximum_rotational_range)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Maximum rotational range must be finite and positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (!std::isfinite(roll_joint_torque_transfer_coefficient_) || std::abs(roll_joint_torque_transfer_coefficient_) < 1e-6) {
        RCLCPP_ERROR(get_node()->get_logger(), "Roll torque transfer coefficient must be finite and non-zero.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (!std::isfinite(pitch_joint_torque_transfer_coefficient_) || std::abs(pitch_joint_torque_transfer_coefficient_) < 1e-6) {
        RCLCPP_ERROR(get_node()->get_logger(), "Pitch torque transfer coefficient must be finite and non-zero.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (!std::isfinite(zero_effort_roll_motor_) || !std::isfinite(zero_effort_pitch_motor_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Zero efforts must be finite.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (params_.zero_timeout <= 0.0 || !std::isfinite(params_.zero_timeout)) {
        RCLCPP_ERROR(get_node()->get_logger(), "zero_timeout must be finite and positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (params_.zero_position_tolerance < 0.0 || !std::isfinite(params_.zero_position_tolerance)) {
        RCLCPP_ERROR(get_node()->get_logger(), "zero_position_tolerance must be finite and non-negative.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (params_.zero_effort_threshold < 0.0 || !std::isfinite(params_.zero_effort_threshold)) {
        RCLCPP_ERROR(get_node()->get_logger(), "zero_effort_threshold must be finite and non-negative.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (params_.zero_stable_count <= 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "zero_stable_count must be positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (params_.time_out <= 0.0 || !std::isfinite(params_.time_out)) {
        RCLCPP_ERROR(get_node()->get_logger(), "time_out must be finite and positive.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (!std::isfinite(max_roll_motor_effort_command_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "max_roll_motor_effort_command must be finite.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (max_roll_motor_effort_command_ < 0.0) {
        RCLCPP_ERROR(get_node()->get_logger(), "max_roll_motor_effort_command must be non-negative.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (!std::isfinite(max_pitch_motor_effort_command_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "max_pitch_motor_effort_command must be finite.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (max_pitch_motor_effort_command_ < 0.0) {
        RCLCPP_ERROR(get_node()->get_logger(), "max_pitch_motor_effort_command must be non-negative.");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (roll_motor_state_velocity_low_pass_coefficient_ <= 0.0 ||
        roll_motor_state_velocity_low_pass_coefficient_ > 1.0 ||
        !std::isfinite(roll_motor_state_velocity_low_pass_coefficient_)) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "roll_motor_state_velocity_low_pass_coefficient must be finite and in (0, 1].");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (pitch_motor_state_velocity_low_pass_coefficient_ <= 0.0 ||
        pitch_motor_state_velocity_low_pass_coefficient_ > 1.0 ||
        !std::isfinite(pitch_motor_state_velocity_low_pass_coefficient_)) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "pitch_motor_state_velocity_low_pass_coefficient must be finite and in (0, 1].");
        return controller_interface::CallbackReturn::ERROR;
    }

    // Infer motor interface names
    auto infer = [&](const std::string & motor, const std::string & suffix) {
        return motor + "/" + suffix;
    };

    params_.roll_motor_state_position = params_.roll_motor_state_position.empty() ?
        infer(params_.roll_motor, "position") : params_.roll_motor_state_position;
    params_.roll_motor_state_velocity = params_.roll_motor_state_velocity.empty() ?
        infer(params_.roll_motor, "velocity") : params_.roll_motor_state_velocity;
    params_.roll_motor_state_effort = params_.roll_motor_state_effort.empty() ?
        infer(params_.roll_motor, "effort") : params_.roll_motor_state_effort;
    params_.roll_motor_command_effort = params_.roll_motor_command_effort.empty() ?
        infer(params_.roll_motor, "effort") : params_.roll_motor_command_effort;
    params_.pitch_motor_state_position = params_.pitch_motor_state_position.empty() ?
        infer(params_.pitch_motor, "position") : params_.pitch_motor_state_position;
    params_.pitch_motor_state_velocity = params_.pitch_motor_state_velocity.empty() ?
        infer(params_.pitch_motor, "velocity") : params_.pitch_motor_state_velocity;
    params_.pitch_motor_state_effort = params_.pitch_motor_state_effort.empty() ?
        infer(params_.pitch_motor, "effort") : params_.pitch_motor_state_effort;
    params_.pitch_motor_command_effort = params_.pitch_motor_command_effort.empty() ?
        infer(params_.pitch_motor, "effort") : params_.pitch_motor_command_effort;

    RCLCPP_INFO(get_node()->get_logger(), "Roll motor state position interface: %s", params_.roll_motor_state_position.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Roll motor state velocity interface: %s", params_.roll_motor_state_velocity.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Roll motor state effort interface: %s", params_.roll_motor_state_effort.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Roll motor command effort interface: %s", params_.roll_motor_command_effort.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Pitch motor state position interface: %s", params_.pitch_motor_state_position.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Pitch motor state velocity interface: %s", params_.pitch_motor_state_velocity.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Pitch motor state effort interface: %s", params_.pitch_motor_state_effort.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "Pitch motor command effort interface: %s", params_.pitch_motor_command_effort.c_str());

    // Debug publishers
    if (debug_mode_) {
        try {
            const std::string & controller_name = std::string(this->get_node()->get_name());

            debug_time_loop_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/time_loop", 1));
            debug_callinterval_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/call_interval", 1));

            debug_roll_motor_state_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_motor + "/state/position", 1));
            debug_roll_motor_state_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_motor + "/state/velocity", 1));
            debug_roll_motor_state_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_motor + "/state/effort", 1));
            debug_pitch_motor_state_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_motor + "/state/position", 1));
            debug_pitch_motor_state_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_motor + "/state/velocity", 1));
            debug_pitch_motor_state_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_motor + "/state/effort", 1));

            debug_roll_motor_expand_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_motor + "/state/expand_position", 1));
            debug_pitch_motor_expand_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_motor + "/state/expand_position", 1));

            debug_roll_motor_command_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_motor + "/ref/effort", 1));
            debug_pitch_motor_command_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_motor + "/ref/effort", 1));

            debug_roll_joint_state_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_joint + "/state/position", 1));
            debug_roll_joint_state_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_joint + "/state/velocity", 1));
            debug_roll_joint_state_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_joint + "/state/effort", 1));
            debug_pitch_joint_state_position_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_joint + "/state/position", 1));
            debug_pitch_joint_state_velocity_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_joint + "/state/velocity", 1));
            debug_pitch_joint_state_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_joint + "/state/effort", 1));

            debug_roll_joint_command_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.roll_joint + "/ref/effort", 1));
            debug_pitch_joint_command_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(controller_name + "/" + params_.pitch_joint + "/ref/effort", 1));

            RCLCPP_INFO(get_node()->get_logger(), "Debug publishers created.");
        } catch (const std::exception & e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed to create publishers: %s", e.what());
            return controller_interface::CallbackReturn::ERROR;
        }
    }

    // check auto_zero_on_start && no_need_zero_motor
    if (params_.no_need_zero_motor){

        RCLCPP_INFO(get_node()->get_logger(), "no_need_zero_motor is true, skipping zeroing procedure and setting zero state to ZERO_SUCCESS");
        zero_state_.store(ZERO_STATE::ZERO_OK);
        roll_motor_circle_counter_->reset(0);
        pitch_motor_circle_counter_->reset(0);

        if(params_.auto_zero_on_start){
            RCLCPP_WARN(get_node()->get_logger(), "auto_zero_on_start is true while no_need_zero_motor is also true, auto zeroing will be skipped");
        }

    }
    else{
        if (params_.auto_zero_on_start) {
            {
                std::lock_guard<std::mutex> lock(zero_start_time_mutex_);
                zero_state_.store(ZERO_STATE::ZERO_INPROGRESS);
                zero_reach_limit_attempts_ = 0;
                zero_start_time_ = this->get_node()->get_clock()->now();
            }
            RCLCPP_INFO(get_node()->get_logger(), "Auto zero on start is enabled, starting zeroing procedure");
        } else {
            zero_state_.store(ZERO_STATE::ZERO_FAIL);
            RCLCPP_INFO(get_node()->get_logger(), "Auto zero on start is disabled, controller will not work until zeroed");
        }
    }

    RCLCPP_INFO(get_node()->get_logger(), "Configured RMHalfDifferentialEffortController");
    refresh_subscription_caches_();
    subscription_refresh_timer_.reset();
    subscription_refresh_timer_ = get_node()->create_wall_timer(
        std::chrono::milliseconds(100),
        [this]() { refresh_subscription_caches_(); });
    reset_velocity_filters_();
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMHalfDifferentialEffortController::on_activate(const rclcpp_lifecycle::State & previous_state) {
    RCLCPP_INFO(get_node()->get_logger(), "Activating RMHalfDifferentialEffortController, previous state: %s", previous_state.label().c_str());
    refresh_subscription_caches_();
    if (!subscription_refresh_timer_) {
        subscription_refresh_timer_ = get_node()->create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() { refresh_subscription_caches_(); });
    }
    reset_velocity_filters_();
    enter_post_zero_hold_();
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMHalfDifferentialEffortController::on_deactivate(const rclcpp_lifecycle::State & previous_state) {
    RCLCPP_INFO(get_node()->get_logger(), "Deactivating RMHalfDifferentialEffortController, from state: %s", previous_state.label().c_str());
    subscription_refresh_timer_.reset();
    zero_state_has_subscribers_cache_.store(false, std::memory_order_relaxed);
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type RMHalfDifferentialEffortController::update_reference_from_subscribers(
    const rclcpp::Time & time, const rclcpp::Duration & period) {
    (void)time;
    (void)period;
    return controller_interface::return_type::OK;
}

bool RMHalfDifferentialEffortController::on_set_chained_mode(bool chained_mode) {
    chainable_ = chained_mode;
    return true;
}

} // namespace RM_hardware_interface
