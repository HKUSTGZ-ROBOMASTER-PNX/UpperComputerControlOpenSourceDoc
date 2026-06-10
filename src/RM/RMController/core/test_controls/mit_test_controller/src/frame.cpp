#include "mit_test_controller/mit_test_controller.hpp"

namespace RM_hardware_interface{

RMMitTestController::RMMitTestController():controller_interface::ChainableControllerInterface(){}

controller_interface::CallbackReturn RMMitTestController::on_init(){

    #ifdef DEBUG
    debug_time_interval_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>( std::string(get_node()->get_name()) + "/time_interval", 1));
    RCLCPP_INFO(get_node()->get_logger(),"Created publisher for topic: %s", (std::string(get_node()->get_name()) + "/time_interval").c_str());
    last_time_ = get_node()->now();
    #endif

    try{
        param_listener_=std::make_shared<mit_test_controller::ParamListener>(get_node());
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(),"Could not initialize parameters: %s",e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    kp_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float32>(
        std::string(get_node()->get_name()) + "/kp",1,
        std::bind(&RMMitTestController::_kp_callback,this,std::placeholders::_1)
    );

    kd_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float32>(
        std::string(get_node()->get_name()) + "/kd",1,
        std::bind(&RMMitTestController::_kd_callback,this,std::placeholders::_1)
    );

    return controller_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface> RMMitTestController::on_export_reference_interfaces(){

    reference_interfaces_.resize(2, 0.0);

    std::vector<hardware_interface::CommandInterface> interfaces;
    interfaces.push_back(hardware_interface::CommandInterface(get_node()->get_name() , params_.joint_name + "/" + "velocity" , &reference_interfaces_[EXPORTED_COMMAND_VELOCITY_INDEX]));
    interfaces.push_back(hardware_interface::CommandInterface(get_node()->get_name() , params_.joint_name + "/" + "position" , &reference_interfaces_[EXPORTED_COMMAND_POSITION_INDEX]));
    RCLCPP_INFO(get_node()->get_logger(),"Exporting reference interface: %s", interfaces.back().get_name().c_str());
    return interfaces;
}

bool RMMitTestController::on_set_chained_mode(bool){
    return true;
}

controller_interface::CallbackReturn RMMitTestController::on_cleanup(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(),"cleaning up from state %s",previous_state.label().c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration RMMitTestController::command_interface_configuration() const{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.push_back(params_.joint_name + "/" + "effort");

    return config;
}

controller_interface::InterfaceConfiguration RMMitTestController::state_interface_configuration() const{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.push_back(params_.joint_name + "/" + "velocity");
    config.names.push_back(params_.joint_name + "/" + "position");
    config.names.push_back(params_.joint_name + "/" + "effort");

    return config;
}


controller_interface::CallbackReturn RMMitTestController::on_activate(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(),"activating from state %s",previous_state.label().c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitTestController::on_deactivate(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(),"deactivating from state %s",previous_state.label().c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type RMMitTestController::update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period){
    (void)time;
    (void)period;
    // nothing to do, as the callback already updated the buffer
    return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn RMMitTestController::on_configure(const rclcpp_lifecycle::State &){
    params_ = param_listener_->get_params();


    // 是否启用链式控制
    chainable_ = params_.chainable;

    if(!chainable_){
        RCLCPP_INFO_STREAM(get_node()->get_logger(),"not in chained mode, subscribing to topic " << "/command");
        command_subscriber_ = get_node()->create_subscription<rm_controller_interface::msg::PositionSpeedCommand>(
            std::string(get_node()->get_name()) + "/command",1,
            std::bind(&RMMitTestController::_command_callback,this,std::placeholders::_1)
        );

        command_buffer_.initRT([](){
            auto a = std::make_shared<rm_controller_interface::msg::PositionSpeedCommand>();
            a->position = 0.0f;
            a->speed = 0.0f;
            return a;
        }());

        RCLCPP_INFO(get_node()->get_logger(),"Set to non-chained mode");

        set_chained_mode(false);
    }
    else{
        set_chained_mode(true);
        RCLCPP_INFO(get_node()->get_logger(),"in chained mode, not subscribing to any topic");
    }

    // 死区
    dead_band_ = params_.DeadBand;
    RCLCPP_INFO(get_node()->get_logger(),"DeadBand set to %f",dead_band_);

    // robot_description_topic_
    robot_description_topic_ = params_.robot_description_topic;
    RCLCPP_INFO(get_node()->get_logger(),"robot_description_topic set to %s",robot_description_topic_.c_str());
    
    rclcpp::QoS qos_profile(rclcpp::KeepLast(1));
    qos_profile.transient_local();

    robot_description_subscriber_ = get_node()->create_subscription<std_msgs::msg::String>(
        robot_description_topic_,qos_profile,
        std::bind(&RMMitTestController::_robot_description_callback,this,std::placeholders::_1)
    );

    // timeout 
    time_out_ = params_.time_out;
    watchdog_ = std::make_unique<RM_hardware_interface::Watchdog>(time_out_);

    RCLCPP_INFO(get_node()->get_logger(),"Timeout set to %f",time_out_);
    
    try{
        // 设置publisher

        velocity_state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/state/velocity", 1));
        RCLCPP_INFO(get_node()->get_logger(),"Created publisher for topic: %s", (std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/state/velocity").c_str());
        effort_state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/state/effort", 1));
        RCLCPP_INFO(get_node()->get_logger(),"Created publisher for topic: %s", (std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/state/effort").c_str());
        position_state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/state/position", 1));
        RCLCPP_INFO(get_node()->get_logger(),"Created publisher for topic: %s", (std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/state/position").c_str());

        position_reference_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/reference/position", 1));
        RCLCPP_INFO(get_node()->get_logger(),"Created publisher for topic: %s", (std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/reference/position").c_str());
        effort_reference_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/reference/effort", 1));
        RCLCPP_INFO(get_node()->get_logger(),"Created publisher for topic: %s", (std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/reference/effort").c_str());
        velocity_reference_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/reference/velocity", 1));
        RCLCPP_INFO(get_node()->get_logger(),"Created publisher for topic: %s", (std::string(get_node()->get_name()) +"/"+ params_.joint_name + "/reference/velocity").c_str());

    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(),"Could not create publishers: %s",e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

}// namespace RM_hardware_interface

