#include "rm_mit_controller/rm_mit_controller.hpp"

namespace RM_hardware_interface{

// 静态常量的定义和初始化
const std::string RMMitController::CONTROL_MODEL_PUBLISHER_TOPIC = "~/control_model";
const std::string RMMitController::SAFE_RESTORE_MODE_CHANGE_SERVICE_NAME = "~/set_safe_restore_mode";

controller_interface::CallbackReturn RMMitController::on_init(){

    param_listener_ = std::make_shared<rm_mit_controller::ParamListener>(get_node());
    params_ = param_listener_->get_params();
    param_topic_prefix_ = params_.param_topic.empty() ?
        std::string(get_node()->get_name()) + "/param" :
        params_.param_topic;

    // get robot_description subscriber
    rclcpp::QoS qos_profile(rclcpp::KeepLast(1));
    qos_profile.transient_local();
    robot_description_topic_ = params_.robot_description_topic;
    robot_description_subscriber_ = get_node()->create_subscription<std_msgs::msg::String>(
        robot_description_topic_,qos_profile,
        std::bind(&RMMitController::robot_description_callback,this,std::placeholders::_1)
    );
    RCLCPP_INFO(get_node()->get_logger(),"Subscribed to robot_description on topic: %s",robot_description_topic_.c_str());

    RCLCPP_INFO(get_node()->get_logger(),"RMMitController initialized");

    return controller_interface::CallbackReturn::SUCCESS;
}

bool RMMitController::on_set_chained_mode(bool){
    return true;
}

controller_interface::CallbackReturn RMMitController::on_cleanup(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(),"cleaning up from state %s",previous_state.label().c_str());

    chained_command_subscriber_.reset();
    cartesian_force_subscriber_.reset();
    control_model_change_service_.reset();
    dynamic_load_config_service_.reset();
    clean_model_subscriber_.reset();
    safe_restore_mode_change_service_.reset();
    clear_cartesian_force_request();

    publisher_subscription_refresh_timer_.reset();
    control_model_publisher_.reset();
    control_model_raw_publisher_.reset();
    gravity_tf_refresh_timer_.reset();
    tf2_listener_.reset();
    tf2_buffer_.reset();
    watch_dog_.reset();

    chained_command_buffer_.writeFromNonRT(nullptr);
    reference_interfaces_.clear();

    joint_debug_publishers_.clear();
    controlled_joint_runtimes_.clear();
    controlled_joint_name_to_model_index_map_.clear();
    all_joint_names_.clear();
    joint_id_is_controlled_.clear();
    joint_chain_fully_controlled_.clear();
    safe_restore_enabled_.store(false);
    safe_restore_mode_.store(false);
    motor_enabled_.store(false);
    previous_motor_disabled_ = true;
    motor_disable_frame_counts_.clear();
    joint_motor_disabled_.clear();
    has_any_velocity_compensation_ = false;
    should_compute_mass_matrix_ = false;
    control_model_msg_mode_ = MITControllerMode::UNDEFINED;
    has_active_control_model_subscriber_cache_.store(false, std::memory_order_relaxed);
    gravity_tf_last_valid_ = false;
    nonlinear_effects_.resize(0);
    gravity_tf_state_buffer_.initRT(GravityTfRuntimeState{});
    cartesian_force_state_buffer_.initRT(CartesianForceRuntimeState{});

    {
        std::lock_guard<std::timed_mutex> lock(target_model_mtx_);
        target_data_.reset();
        target_model_.reset();
        original_model_.reset();
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::on_activate(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(),"activating from state %s",previous_state.label().c_str());
    _refresh_publisher_subscription_caches();
    if(!publisher_subscription_refresh_timer_){
        publisher_subscription_refresh_timer_ = get_node()->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&RMMitController::refresh_publisher_subscription_caches_callback, this)
        );
    }
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::on_deactivate(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(),"deactivating from state %s",previous_state.label().c_str());
    publisher_subscription_refresh_timer_.reset();
    has_active_control_model_subscriber_cache_.store(false, std::memory_order_relaxed);
    has_any_active_debug_subscriber_cache_.store(false, std::memory_order_relaxed);
    safe_restore_mode_.store(false);
    motor_enabled_.store(false);
    previous_motor_disabled_ = true;
    motor_disable_frame_counts_.assign(controlled_joint_runtimes_.size(), 0);
    joint_motor_disabled_.assign(controlled_joint_runtimes_.size(), false);
    clear_cartesian_force_request();
    return controller_interface::CallbackReturn::SUCCESS;
}




} // namespace RM_hardware_interface
