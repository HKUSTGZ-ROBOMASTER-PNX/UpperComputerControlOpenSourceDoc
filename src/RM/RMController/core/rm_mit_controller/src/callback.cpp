#include "rm_mit_controller/rm_mit_controller.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace RM_hardware_interface{

void RMMitController::robot_description_callback(const std_msgs::msg::String::SharedPtr msg){
    std::lock_guard<std::mutex> lock(model_mtx_);
    if(model_==nullptr){
        try{
            model_ = std::make_unique<pinocchio::Model>();
            pinocchio::urdf::buildModelFromXML(msg->data, *model_);
            data_ = std::make_unique<pinocchio::Data>(*model_);
            RCLCPP_INFO(get_node()->get_logger(),"Succesfully parsed robot_description and built Pinocchio model with %u joints",model_->njoints);
        }
        catch(const std::exception & e){
            RCLCPP_ERROR(get_node()->get_logger(),"Could not parse robot_description and build Pinocchio model: %s",e.what());
            model_.reset();
            data_.reset();
        }
    }
}

void RMMitController::chained_command_callback(
    const rm_controller_interface::msg::JointsTargetCommand::SharedPtr msg){
    auto command_ptr = std::make_shared<rm_controller_interface::msg::JointsTargetCommand>(*msg);
    chained_command_buffer_.writeFromNonRT(command_ptr);
    if(watch_dog_){
        watch_dog_->reset();
    }
}

void RMMitController::cartesian_force_command_callback(
    const rm_controller_interface::msg::JointCartesianForceCommand::SharedPtr msg){
    if(!msg){
        clear_cartesian_force_request();
        return;
    }

    if(msg->target_joint.empty() ||
       msg->application_frame.empty() ||
       msg->force.header.frame_id.empty() ||
       msg->valid_for_sec <= 0.0 ||
       !std::isfinite(msg->valid_for_sec) ||
       !std::isfinite(msg->force.vector.x) ||
       !std::isfinite(msg->force.vector.y) ||
       !std::isfinite(msg->force.vector.z)){
        RCLCPP_WARN(get_node()->get_logger(),
            "Rejected cartesian force command due to invalid joint/frame/value fields");
        clear_cartesian_force_request();
        return;
    }

    pinocchio::JointIndex target_joint_id = 0;
    size_t controlled_index = controlled_joint_runtimes_.size();
    const char * rejection_reason = nullptr;
    {
        std::unique_lock<std::timed_mutex> lock(target_model_mtx_, std::defer_lock);
        if(!lock.try_lock()){
            RCLCPP_WARN(get_node()->get_logger(),
                "Rejected cartesian force command because target_model lock is busy");
            return;
        }

        if(!target_model_){
            rejection_reason = "target_model_ is not ready";
        }
        else if(!target_model_->existJointName(msg->target_joint)){
            rejection_reason = "unknown target_joint";
        }
        else{
            target_joint_id = target_model_->getJointId(msg->target_joint);
        }
        if(!rejection_reason &&
           (target_joint_id >= joint_id_is_controlled_.size() || !joint_id_is_controlled_[target_joint_id])){
            rejection_reason = "target_joint is not controlled";
        }
        if(!rejection_reason){
            controlled_index = joint_id_to_controlled_index_[target_joint_id];
        }
        if(!rejection_reason && controlled_index >= controlled_joint_runtimes_.size()){
            rejection_reason = "target_joint is not mapped to a controlled runtime";
        }
        if(!rejection_reason &&
           controlled_joint_runtimes_[controlled_index].anchor_body_frame_id == 0){
            rejection_reason = "target_joint has no anchor BODY frame";
        }
        if(!rejection_reason &&
           (target_joint_id >= joint_chain_fully_controlled_.size() ||
            !joint_chain_fully_controlled_[target_joint_id])){
            rejection_reason = "target_joint has uncontrolled upstream joints";
        }
    }

    if(rejection_reason){
        RCLCPP_WARN(get_node()->get_logger(),
            "Rejected cartesian force command for joint %s / frame %s: %s",
            msg->target_joint.c_str(),
            msg->application_frame.c_str(),
            rejection_reason);
        clear_cartesian_force_request();
        return;
    }

    if(!tf2_buffer_){
        RCLCPP_WARN(get_node()->get_logger(),
            "Rejected cartesian force command because tf2 buffer is not ready");
        clear_cartesian_force_request();
        return;
    }

    const auto & anchor_runtime = controlled_joint_runtimes_[controlled_index];
    const std::string & anchor_body_frame_name = anchor_runtime.anchor_body_frame_name;
    geometry_msgs::msg::Vector3Stamped anchor_force_msg;
    geometry_msgs::msg::TransformStamped anchor_from_application_tf;
    try{
        const rclcpp::Time source_time(msg->force.header.stamp);
        const rclcpp::Time transform_time =
            source_time.nanoseconds() == 0 ? get_node()->get_clock()->now() : source_time;
        const auto force_transform = tf2_buffer_->lookupTransform(
            anchor_body_frame_name,
            msg->force.header.frame_id,
            transform_time,
            rclcpp::Duration::from_seconds(0.1));
        tf2::doTransform(msg->force, anchor_force_msg, force_transform);
        anchor_from_application_tf = tf2_buffer_->lookupTransform(
            anchor_body_frame_name,
            msg->application_frame,
            transform_time,
            rclcpp::Duration::from_seconds(0.1));
    }
    catch(const tf2::TransformException & e){
        RCLCPP_WARN(get_node()->get_logger(),
            "Rejected cartesian force command due to TF failure for target joint %s anchor frame %s: %s",
            msg->target_joint.c_str(),
            anchor_body_frame_name.c_str(),
            e.what());
        clear_cartesian_force_request();
        return;
    }
    if(!std::isfinite(anchor_force_msg.vector.x) ||
       !std::isfinite(anchor_force_msg.vector.y) ||
       !std::isfinite(anchor_force_msg.vector.z)){
        RCLCPP_WARN(get_node()->get_logger(),
            "Rejected cartesian force command because transformed force is not finite");
        clear_cartesian_force_request();
        return;
    }

    const Eigen::Vector3d force_anchor(
        anchor_force_msg.vector.x,
        anchor_force_msg.vector.y,
        anchor_force_msg.vector.z);
    const Eigen::Vector3d r_anchor_to_application(
        anchor_from_application_tf.transform.translation.x,
        anchor_from_application_tf.transform.translation.y,
        anchor_from_application_tf.transform.translation.z);
    const Eigen::Vector3d torque_anchor = r_anchor_to_application.cross(force_anchor);

    const int64_t valid_for_ns = rclcpp::Duration::from_seconds(msg->valid_for_sec).nanoseconds();
    if(valid_for_ns <= 0){
        RCLCPP_WARN(get_node()->get_logger(),
            "Rejected cartesian force command because valid_for_sec is too small after conversion");
        clear_cartesian_force_request();
        return;
    }
    CartesianForceRuntimeState next_state;
    next_state.valid = true;
    next_state.target_joint_id = target_joint_id;
    next_state.anchor_frame_id = anchor_runtime.anchor_body_frame_id;
    next_state.wrench_anchor_local[0] = force_anchor.x();
    next_state.wrench_anchor_local[1] = force_anchor.y();
    next_state.wrench_anchor_local[2] = force_anchor.z();
    next_state.wrench_anchor_local[3] = torque_anchor.x();
    next_state.wrench_anchor_local[4] = torque_anchor.y();
    next_state.wrench_anchor_local[5] = torque_anchor.z();
    next_state.received_time_ns = get_node()->get_clock()->now().nanoseconds();
    next_state.valid_for_ns = valid_for_ns;
    cartesian_force_state_buffer_.writeFromNonRT(next_state);
}

void RMMitController::clean_model_callback(const std_msgs::msg::Bool::SharedPtr msg){
    if(msg->data){
        clean_model_ = true;
        RCLCPP_INFO(get_node()->get_logger(),"cleaned all additional loads from target_model");
    }
}

void RMMitController::safe_restore_mode_change_service_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response){
    safe_restore_enabled_.store(request->data);
    if(!request->data){
        safe_restore_mode_.store(false);
    }
    response->success = true;
    response->message = request->data ? "safe restore mode enabled" : "safe restore mode disabled";
    RCLCPP_INFO(get_node()->get_logger(), "%s", response->message.c_str());
}

void RMMitController::refresh_publisher_subscription_caches_callback(){
    _refresh_publisher_subscription_caches();
}

void RMMitController::refresh_gravity_tf_cache_callback(){
    refresh_gravity_tf_cache();
}

void RMMitController::control_model_change_service_callback(
    const std::shared_ptr<rm_controller_interface::srv::MITControllerModelChange::Request> request,
    std::shared_ptr<rm_controller_interface::srv::MITControllerModelChange::Response> response){
    MITControllerMode requested_mode = string_to_mit_controller_mode(request->target_control_model);
    if(requested_mode == MITControllerMode::UNDEFINED){
        RCLCPP_WARN(get_node()->get_logger(),"requested control model is UNDEFINED");
        response->success = false;
        return;
    }

    if(requested_mode != MITControllerMode::GRAVITY &&
       requested_mode != MITControllerMode::IMPEDANCE){
        RCLCPP_WARN(get_node()->get_logger(),
            "requested control model %s is not a public mode, only GRAVITY and IMPEDANCE are accepted",
            request->target_control_model.c_str());
        response->success = false;
        return;
    }

    if(requested_mode == current_control_mode_.load()){
        RCLCPP_INFO(get_node()->get_logger(),"requested control model %s is same as current control model",
            mit_controller_mode_to_string(requested_mode).c_str());
        response->success = true;
        return;
    }
    RCLCPP_INFO(get_node()->get_logger(),"changing control model from %s to %s",
        mit_controller_mode_to_string(current_control_mode_.load()).c_str(),
        mit_controller_mode_to_string(requested_mode).c_str());
    current_control_mode_ = requested_mode;
    response->success = true;
}

void RMMitController::dynamic_load_config_callback(
    const std::shared_ptr<rm_controller_interface::srv::DynamicLoadConfig::Request> request,
    std::shared_ptr<rm_controller_interface::srv::DynamicLoadConfig::Response> response){
    std::unique_lock<std::timed_mutex> lock(target_model_mtx_, std::defer_lock);
    if(!lock.try_lock_for(std::chrono::milliseconds(5))){
        RCLCPP_WARN(get_node()->get_logger(),
            "dynamic_load_config timed out when waiting for target_model lock");
        response->success = false;
        return;
    }

    if(!target_model_ || !target_data_){
        RCLCPP_ERROR(get_node()->get_logger(),
            "target model is not ready for dynamic load config");
        response->success = false;
        return;
    }

    if(!target_model_->existJointName(request->attach_joint_name)){
        RCLCPP_ERROR(get_node()->get_logger(),"joint_name %s not exist in target_model",request->attach_joint_name.c_str());
        response->success = false;
        return;
    }

    Eigen::Matrix3d inertia;
    inertia <<
        request->load_inertia_xx, request->load_inertia_xy, request->load_inertia_xz,
        -request->load_inertia_xy, request->load_inertia_yy, request->load_inertia_yz,
        -request->load_inertia_xz, -request->load_inertia_yz, -request->load_inertia_zz;

    Eigen::Vector3d com;
    com <<
        request->load_position.x,
        request->load_position.y,
        request->load_position.z;

    pinocchio::Inertia load_inertia(
        request->load_mass,
        com,
        inertia
    );

    pinocchio::JointIndex joint_id = target_model_->getJointId(request->attach_joint_name);

    target_model_->inertias[joint_id] = target_model_->inertias[joint_id] + load_inertia;

    RCLCPP_INFO(get_node()->get_logger(),"dynamically loaded configuration to target_model");
    response->success = true;
}

} // namespace RM_hardware_interface
