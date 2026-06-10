#include "rm_chasis_power_controller/rm_chasis_power_controller.hpp"

namespace RM_hardware_interface{

controller_interface::CallbackReturn RMChasisPowerController::on_init(){
    try{
        param_listener_ = std::make_shared<rm_chasis_power_controller::ParamListener>(get_node());
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to create ParamListener: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_node()->get_logger(), "RMChasisPowerController initialized");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration RMChasisPowerController::command_interface_configuration() const{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    
    for(const auto & motor_name : params_.motor_effort_command_names){
        config.names.push_back(motor_name);
    }
    return config;
}

controller_interface::InterfaceConfiguration RMChasisPowerController::state_interface_configuration() const{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    
    for(const auto & motor_name : params_.motor_velocity_state_names){
        config.names.push_back(motor_name);
    }
    if(has_real_power_){
        config.names.push_back(params_.real_power_state_name);
    }
    return config;
}

std::vector<hardware_interface::CommandInterface> RMChasisPowerController::on_export_reference_interfaces(){

    std::vector<hardware_interface::CommandInterface> ifaces;
    reference_interfaces_.resize(motor_names_.size());

    for(size_t i=0; i<motor_names_.size(); ++i){
        ifaces.push_back(hardware_interface::CommandInterface(std::string(get_node()->get_name()) + "/" + motor_names_[i], params_.motor_export_effort_name, &reference_interfaces_[i]));
    }
    return ifaces;
}

controller_interface::CallbackReturn RMChasisPowerController::on_cleanup(const rclcpp_lifecycle::State & previous_state){
    current_state_velocities_.clear();
    current_ref_efforts_.clear();
    adjusted_effort_commands_.clear();
    estimated_powers_.clear();
    motor_power_models_.clear();
    RCLCPP_INFO(get_node()->get_logger(), "RMChasisPowerController cleaned up from state %s", previous_state.label().c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMChasisPowerController::on_activate(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "RMChasisPowerController activated from state %s", previous_state.label().c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMChasisPowerController::on_deactivate(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "RMChasisPowerController deactivated from state %s", previous_state.label().c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type RMChasisPowerController::update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period){
    // no topic-based refs yet
    (void)time;
    (void)period;
    return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn RMChasisPowerController::on_configure(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "Configuring RMChasisPowerController from %s", previous_state.label().c_str());

    try{
        params_ = param_listener_->get_params();
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to get parameters: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    motor_names_ = params_.motor_names;

    motor_count_ = motor_names_.size();
    current_state_velocities_.assign(motor_count_, 0.0);
    current_ref_efforts_.assign(motor_count_, 0.0);
    adjusted_effort_commands_.assign(motor_count_, 0.0);
    estimated_powers_.assign(motor_count_, 0.0);
    RCLCPP_INFO(get_node()->get_logger(), "Number of motors: %d", motor_count_);

    auto exam_auto_fill_vector = [this](std::vector<std::string> & vec, const std::string & suffix) -> bool{
        if(vec.size() == motor_names_.size()){
            return true;
        }
        else if(vec.empty()){
            for(size_t i=0; i<motor_names_.size(); ++i){
                vec.push_back(motor_names_[i] + "/" + suffix);
            }
            return true;
        }
        return false;
    };

    if(!exam_auto_fill_vector(params_.motor_velocity_state_names, "velocity")){
        RCLCPP_ERROR(get_node()->get_logger(), "motor_velocity_state_names size (%zu) does not match motor_names size (%zu) and cannot be auto-filled.", params_.motor_velocity_state_names.size(), motor_names_.size());
        return controller_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_node()->get_logger(), "Motor velocity state names:");
    for(const auto & name : params_.motor_velocity_state_names){
        RCLCPP_INFO(get_node()->get_logger(), "  %s", name.c_str());
    }

    if(!exam_auto_fill_vector(params_.motor_effort_command_names, "effort")){
        RCLCPP_ERROR(get_node()->get_logger(), "motor_effort_command_names size (%zu) does not match motor_names size (%zu) and cannot be auto-filled.", params_.motor_effort_command_names.size(), motor_names_.size());
        return controller_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_node()->get_logger(), "Motor effort command names:");
    for(const auto & name : params_.motor_effort_command_names){
        RCLCPP_INFO(get_node()->get_logger(), "  %s", name.c_str());
    }

    // 检查参数
    if(params_.real_power_state_name.empty()){
        has_real_power_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "No real power state name provided, real power state interface will not be used.");
    }
    else{
        has_real_power_ = true;
        RCLCPP_INFO(get_node()->get_logger(), "Real power state name: %s", params_.real_power_state_name.c_str());
    }

    // k1
    if(params_.k1.size() != motor_names_.size()){
        RCLCPP_ERROR(get_node()->get_logger(), "k1 size (%zu) does not match motor_names size (%zu).", params_.k1.size(), motor_names_.size());
        return controller_interface::CallbackReturn::ERROR;
    }
    // k2
    if(params_.k2.size() != motor_names_.size()){
        RCLCPP_ERROR(get_node()->get_logger(), "k2 size (%zu) does not match motor_names size (%zu).", params_.k2.size(), motor_names_.size()); 
        return controller_interface::CallbackReturn::ERROR;
    }
    // alpha
    if(params_.alpha.size() != motor_names_.size()){
        RCLCPP_ERROR(get_node()->get_logger(), "alpha size (%zu) does not match motor_names size (%zu).", params_.alpha.size(), motor_names_.size());
        return controller_interface::CallbackReturn::ERROR;
    }

    // power_limit_max
    if(params_.power_limit_max <= 0.0){
        RCLCPP_ERROR(get_node()->get_logger(), "power_limit_max (%f) must be positive.", params_.power_limit_max);
        return controller_interface::CallbackReturn::ERROR;
    }
    power_limit_.store(params_.power_limit_max);

    // 创建电机功率模型
    motor_power_models_.clear();
    motor_power_models_.reserve(motor_names_.size());
    for(size_t i=0; i<motor_names_.size(); ++i){
        motor_power_models_.push_back(std::make_shared<MotorPowerControl>(params_.k1[i], params_.k2[i], params_.alpha[i]));
        RCLCPP_INFO(get_node()->get_logger(), "Motor %s power model: k1=%f, k2=%f, alpha=%f", motor_names_[i].c_str(), params_.k1[i], params_.k2[i], params_.alpha[i]);
    }

    // debug
    debug_ = params_.debug_mode;
    RCLCPP_INFO(get_node()->get_logger(), "Debug mode: %s", debug_ ? "ON" : "OFF");

    // 创建sub for power limit
    power_limit_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float64>(
        params_.power_limit_topic_name,
        rclcpp::SystemDefaultsQoS(),
        [this](const std_msgs::msg::Float64::SharedPtr msg){
            power_limit_.store(msg->data);
            if(debug_){
                RCLCPP_INFO(get_node()->get_logger(), "Received new power limit: %f", msg->data);
            }
        }
    );

    // debug pub
    if(debug_){
    
        total_power_limit_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
            get_node()->create_publisher<std_msgs::msg::Float32>(
                get_name() + "/total_limit_power",
                rclcpp::SystemDefaultsQoS()
            )
        );

        total_power_estimate_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
            get_node()->create_publisher<std_msgs::msg::Float32>(
                get_name() + "/total_estimate_power",
                rclcpp::SystemDefaultsQoS()
            )
        );

        if(has_real_power_){
            total_real_power_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    get_name() + "/total_real_power",
                    rclcpp::SystemDefaultsQoS()
                )
            );
        }

        power_estimate_publishers_.clear();
        effort_command_publishers_.clear();
        effort_cal_publishers_.clear();
        speed_publishers_.clear();
        for(const auto & motor_name : motor_names_){
            power_estimate_publishers_.push_back(std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    get_name() + "/" + motor_name + "/power_estimate",
                    rclcpp::SystemDefaultsQoS()
                )
            ));
            effort_command_publishers_.push_back(std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    get_name() + "/" + motor_name + "/effort_command",
                    rclcpp::SystemDefaultsQoS()
                )
            ));
            effort_cal_publishers_.push_back(std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    get_name() + "/" + motor_name + "/effort_calculated",
                    rclcpp::SystemDefaultsQoS()
                )
            ));
            speed_publishers_.push_back(std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    get_name() + "/" + motor_name + "/velocity",
                    rclcpp::SystemDefaultsQoS()
                )
            ));
        }
    }

    RCLCPP_INFO(get_node()->get_logger(), "RMChasisPowerController configured successfully");
    return controller_interface::CallbackReturn::SUCCESS;

}

} // namespace RM_hardware_interface
