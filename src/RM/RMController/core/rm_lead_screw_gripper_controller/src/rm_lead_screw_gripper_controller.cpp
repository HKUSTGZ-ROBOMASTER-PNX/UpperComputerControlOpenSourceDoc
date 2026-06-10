#include "rm_lead_screw_gripper_controller/rm_lead_screw_gripper_controller.hpp"

namespace RM_hardware_interface {

namespace {

bool has_subscribers(const rclcpp::PublisherBase::SharedPtr & publisher) {
    return publisher &&
           (publisher->get_subscription_count() + publisher->get_intra_process_subscription_count()) > 0U;
}

}  // namespace

RMLeadScrewGripperController::RMLeadScrewGripperController() {}

void RMLeadScrewGripperController::refresh_subscription_caches_() {
    zero_state_has_subscribers_cache_.store(
        has_subscribers(zero_state_raw_publisher_), std::memory_order_relaxed);
    gripper_state_has_subscribers_cache_.store(
        has_subscribers(gripper_state_raw_publisher_), std::memory_order_relaxed);
}

controller_interface::CallbackReturn RMLeadScrewGripperController::on_init() {
    try {
        param_listener_ = std::make_shared<rm_lead_screw_gripper_controller::ParamListener>(
            get_node());
    } catch (const std::exception & e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Exception thrown during param listener init: %s",
                    e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMLeadScrewGripperController::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) {
    subscription_refresh_timer_.reset();
    zero_state_has_subscribers_cache_.store(false, std::memory_order_relaxed);
    gripper_state_has_subscribers_cache_.store(false, std::memory_order_relaxed);

    // 加载参数
    try {
        params_ = param_listener_->get_params();
    } catch (const std::exception & e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Could not get parameters: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    // 参数推导和填充默认值
    fill_default_parameters_();

    // 初始化圆周计数器
    circle_counter_ = std::make_shared<CircleCounter>();
    circle_counter_->init(2.0 * M_PI, params_.zero_position);

    // 初始化看门狗
    try {
        watch_dog_ = std::make_shared<RM_hardware_interface::Watchdog>(params_.time_out);
    } catch (const std::exception & e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to create watch dog: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    // 初始化命令订阅
    std::string open_topic = params_.open_command_topic.empty()
                                ? (std::string(get_node()->get_name()) + "/open")
                                : params_.open_command_topic;
    open_command_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
        open_topic, 1,
        std::bind(&RMLeadScrewGripperController::open_command_callback_, this,
                  std::placeholders::_1));

    std::string close_topic = params_.close_command_topic.empty()
                                 ? (std::string(get_node()->get_name()) + "/close")
                                 : params_.close_command_topic;
    close_command_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
        close_topic, 1,
        std::bind(&RMLeadScrewGripperController::close_command_callback_, this,
                  std::placeholders::_1));

    std::string effort_topic = params_.effort_command_topic.empty()
                                  ? (std::string(get_node()->get_name()) + "/effort_command")
                                  : params_.effort_command_topic;
    effort_command_sub_ = get_node()->create_subscription<std_msgs::msg::Float64>(
        effort_topic, 1,
        std::bind(&RMLeadScrewGripperController::effort_command_callback_, this,
                  std::placeholders::_1));

    RCLCPP_INFO(get_node()->get_logger(), "Subscribed to open: %s, close: %s, effort: %s",
                open_topic.c_str(), close_topic.c_str(), effort_topic.c_str());

    // 初始化置零命令订阅
    std::string zero_topic =
        params_.zero_topic.empty() ? (std::string(get_node()->get_name()) + "/zero")
                                    : params_.zero_topic;
    zero_subscriber_ = get_node()->create_subscription<std_msgs::msg::Bool>(
        zero_topic, 1,
        std::bind(&RMLeadScrewGripperController::zero_callback_, this, std::placeholders::_1));

    // 初始化强制置零命令订阅
    std::string force_zero_topic =
        params_.force_zero_topic.empty() ? (std::string(get_node()->get_name()) + "/force_zero")
                                            : params_.force_zero_topic;
    force_zero_subscriber_ = get_node()->create_subscription<std_msgs::msg::Bool>(
        force_zero_topic, 1,
        std::bind(&RMLeadScrewGripperController::force_zero_callback_, this,
                    std::placeholders::_1));

    // 初始化置零状态发布者
    std::string zero_state_topic =
        params_.zero_state_topic.empty() ? (std::string(get_node()->get_name()) + "/zero_state")
                                            : params_.zero_state_topic;
    zero_state_raw_publisher_ = get_node()->create_publisher<std_msgs::msg::Int8>(zero_state_topic, 1);
    zero_state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>>(
        zero_state_raw_publisher_);

    gripper_state_raw_publisher_ = get_node()->create_publisher<std_msgs::msg::Int8>(
            params_.gripper_state_topic.empty()
                ? (std::string(get_node()->get_name()) + "/gripper_state")
                : params_.gripper_state_topic,
            1);
    gripper_state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>>(
        gripper_state_raw_publisher_);
    refresh_subscription_caches_();
    subscription_refresh_timer_.reset();
    subscription_refresh_timer_ = get_node()->create_wall_timer(
        std::chrono::milliseconds(100),
        [this]() { refresh_subscription_caches_(); });

    // 初始化 Debug 发布者（如果启用 debug 模式）
    if (params_.debug_mode) {
        std::string prefix = std::string(get_node()->get_name());

        debug_motor_position_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(prefix + "/debug/motor_position",
                                                                    1));

        debug_motor_velocity_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(prefix + "/debug/motor_velocity",
                                                                    1));

        debug_motor_effort_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(prefix + "/debug/motor_effort",
                                                                    1));

        debug_gripper_position_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(prefix + "/debug/gripper_position",
                                                                    1));

        debug_gripper_velocity_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(prefix + "/debug/gripper_velocity",
                                                                    1));

        debug_gripper_effort_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(prefix + "/debug/gripper_effort",
                                                                    1));

        debug_command_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(prefix + "/debug/command", 1));

        debug_motor_command_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(prefix + "/debug/motor_command",
                                                                    1));

        RCLCPP_INFO(get_node()->get_logger(), "Debug mode enabled, publishing debug information");
    }

    // 初始化置零状态
    if (params_.auto_zero_on_start) {
        zero_state_ = ZERO_STATE::ZERO_INPROGRESS;
        zero_start_time_ = get_node()->now();
        stall_detect_counter_ = 0;
        RCLCPP_INFO(get_node()->get_logger(), "Auto-zeroing enabled, starting zero procedure");
    } else {
        zero_state_ = ZERO_STATE::ZERO_FAIL;
    }

    RCLCPP_INFO(get_node()->get_logger(), "rm_lead_screw_gripper_controller configured successfully");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMLeadScrewGripperController::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
    refresh_subscription_caches_();
    if (!subscription_refresh_timer_) {
        subscription_refresh_timer_ = get_node()->create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() { refresh_subscription_caches_(); });
    }

    // 初始化夹爪状态
    gripper_state_ = GRIPPER_STATE::IDLE;
    close_stall_counter_ = 0;
    open_stall_counter_ = 0;
    last_gripper_position_ = 0.0;

    RCLCPP_INFO(get_node()->get_logger(), "rm_lead_screw_gripper_controller activated");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMLeadScrewGripperController::on_cleanup(
    const rclcpp_lifecycle::State & /*previous_state*/) {
    subscription_refresh_timer_.reset();
    zero_state_has_subscribers_cache_.store(false, std::memory_order_relaxed);
    gripper_state_has_subscribers_cache_.store(false, std::memory_order_relaxed);

    open_command_sub_.reset();
    close_command_sub_.reset();
    effort_command_sub_.reset();
    zero_subscriber_.reset();
    force_zero_subscriber_.reset();

    zero_state_publisher_.reset();
    zero_state_raw_publisher_.reset();
    gripper_state_publisher_.reset();
    gripper_state_raw_publisher_.reset();

    debug_motor_position_publisher_.reset();
    debug_motor_velocity_publisher_.reset();
    debug_motor_effort_publisher_.reset();
    debug_gripper_position_publisher_.reset();
    debug_gripper_velocity_publisher_.reset();
    debug_gripper_effort_publisher_.reset();
    debug_command_publisher_.reset();
    debug_motor_command_publisher_.reset();

    watch_dog_.reset();
    circle_counter_.reset();
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMLeadScrewGripperController::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
    subscription_refresh_timer_.reset();
    zero_state_has_subscribers_cache_.store(false, std::memory_order_relaxed);
    gripper_state_has_subscribers_cache_.store(false, std::memory_order_relaxed);
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
RMLeadScrewGripperController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.push_back(params_.motor_effort_command_name);
    return config;
}

controller_interface::InterfaceConfiguration
RMLeadScrewGripperController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.push_back(params_.motor_position_state_name);
    config.names.push_back(params_.motor_velocity_state_name);
    config.names.push_back(params_.motor_effort_state_name);
    return config;
}

void RMLeadScrewGripperController::fill_default_parameters_() {
    // 填充电机位置状态接口名
    if (params_.motor_position_state_name.empty()) {
        params_.motor_position_state_name = params_.motor_name + "/position";
    }

    // 填充电机速度状态接口名
    if (params_.motor_velocity_state_name.empty()) {
        params_.motor_velocity_state_name = params_.motor_name + "/velocity";
    }

    // 填充电机力矩状态接口名
    if (params_.motor_effort_state_name.empty()) {
        params_.motor_effort_state_name = params_.motor_name + "/effort";
    }

    // 填充电机力矩命令接口名
    if (params_.motor_effort_command_name.empty()) {
        params_.motor_effort_command_name = params_.motor_name + "/effort";
    }

    RCLCPP_INFO(get_node()->get_logger(),
                "Parameter defaults filled: position_state=%s, velocity_state=%s, "
                "effort_state=%s, effort_command=%s",
                params_.motor_position_state_name.c_str(),
                params_.motor_velocity_state_name.c_str(), params_.motor_effort_state_name.c_str(),
                params_.motor_effort_command_name.c_str());
}

std::vector<hardware_interface::StateInterface> RMLeadScrewGripperController::on_export_state_interfaces(){

    std::vector<hardware_interface::StateInterface> state_interfaces;
    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            std::string(get_node()->get_name()) + "/" + params_.left_gripper_joint_name, "position", &gripper_left_position_
        )
    );

    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            std::string(get_node()->get_name()) + "/" + params_.left_gripper_joint_name, "velocity", &gripper_left_velocity_
        )
    );

    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            std::string(get_node()->get_name()) + "/" + params_.left_gripper_joint_name, "effort", &gripper_left_effort_
        )
    );

    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            std::string(get_node()->get_name()) + "/" + params_.right_gripper_joint_name, "position", &gripper_right_position_
        )
    );

    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            std::string(get_node()->get_name()) + "/" + params_.right_gripper_joint_name, "velocity", &gripper_right_velocity_
        )
    );

    state_interfaces.emplace_back(
        hardware_interface::StateInterface(
            std::string(get_node()->get_name()) + "/" + params_.right_gripper_joint_name, "effort", &gripper_right_effort_
        )
    );

    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> RMLeadScrewGripperController::on_export_reference_interfaces() {

    return {};

}

controller_interface::return_type RMLeadScrewGripperController::update_reference_from_subscribers(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/){
    return controller_interface::return_type::OK;
}

bool RMLeadScrewGripperController::on_set_chained_mode(bool chained_mode) {
    RCLCPP_INFO(get_node()->get_logger(), "Chained mode set to: %s", chained_mode ? "true" : "false");
    return true;
}

}  // namespace RM_hardware_interface
