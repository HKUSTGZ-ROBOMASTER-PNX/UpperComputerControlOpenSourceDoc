
#include "rm_mit_controller/rm_mit_controller.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace RM_hardware_interface{

namespace{
template<typename T>
bool expand_param_vector(
    std::vector<T> & param,
    size_t dof,
    const std::string & name,
    const rclcpp::Logger & logger,
    T default_value,
    bool allow_single_value){
    const bool wrong_size = param.size() != 0 &&
                            param.size() != dof &&
                            !(allow_single_value && param.size() == 1);
    if(wrong_size){
        RCLCPP_ERROR(logger,"%s size must be %s", name.c_str(),
            allow_single_value ? "equal to controlled_joints size or 1" : "equal to controlled_joints size");
        RCLCPP_ERROR(logger,"controlled_joints size: %zu, %s size: %zu",
            dof, name.c_str(), param.size());
        return false;
    }
    if(param.empty()){
        param.assign(dof, default_value);
    }
    else if(allow_single_value && param.size() == 1){
        param.assign(dof, param.front());
    }
    return true;
}
} // namespace


controller_interface::CallbackReturn RMMitController::on_configure(const rclcpp_lifecycle::State &){
    RCLCPP_INFO(get_node()->get_logger(),"configuring RMMitController");

    control_period_sec_ = 1.0/static_cast<double>(get_update_rate());
    RCLCPP_INFO(get_node()->get_logger(),"control period sec: %f",control_period_sec_);

    if(auto ret = wait_for_robot_model(); ret != controller_interface::CallbackReturn::SUCCESS){
        return ret;
    }

    if(auto ret = build_target_model(); ret != controller_interface::CallbackReturn::SUCCESS){
        return ret;
    }

    if(auto ret = validate_gravity_tf_config(); ret != controller_interface::CallbackReturn::SUCCESS){
        return ret;
    }

    if(auto ret = init_joint_sets(); ret != controller_interface::CallbackReturn::SUCCESS){
        return ret;
    }

    if(auto ret = validate_and_prepare_control_params(); ret != controller_interface::CallbackReturn::SUCCESS){
        return ret;
    }

    if(auto ret = create_param_handles_and_pid(); ret != controller_interface::CallbackReturn::SUCCESS){
        return ret;
    }

    if(auto ret = configure_mit_and_interface_index(); ret != controller_interface::CallbackReturn::SUCCESS){
        return ret;
    }

    if(auto ret = setup_comm_channels(); ret != controller_interface::CallbackReturn::SUCCESS){
        return ret;
    }

    if(auto ret = initialize_runtime_state(); ret != controller_interface::CallbackReturn::SUCCESS){
        return ret;
    }

    if(!config_safe_restore_model()){
        RCLCPP_ERROR(get_node()->get_logger(),"failed to config safe restore model");
        return controller_interface::CallbackReturn::ERROR;
    }

    if(!config_disturbance_observers()){
        RCLCPP_ERROR(get_node()->get_logger(),"failed to config disturbance observers");
        return controller_interface::CallbackReturn::ERROR;
    }

    _refresh_publisher_subscription_caches();
    publisher_subscription_refresh_timer_ = get_node()->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&RMMitController::refresh_publisher_subscription_caches_callback, this)
    );

    RCLCPP_INFO(get_node()->get_logger(),"RMMitController configured successfully");

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::wait_for_robot_model(){
    auto logger = get_node()->get_logger();
    while(rclcpp::ok()){
        {
            std::lock_guard<std::mutex> lock(model_mtx_);
            if(model_){
                RCLCPP_INFO(logger,"Pinocchio model is ready with %u joints",model_->njoints);
                robot_description_subscriber_ = nullptr;
                return controller_interface::CallbackReturn::SUCCESS;
            }
        }
        RCLCPP_INFO_THROTTLE(logger, *get_node()->get_clock(), 500,
            "Waiting for robot_description on topic: %s",robot_description_topic_.c_str());
        rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
    RCLCPP_ERROR(logger,"Interrupted while waiting for robot_description");
    return controller_interface::CallbackReturn::ERROR;
}

controller_interface::CallbackReturn RMMitController::build_target_model(){
    auto logger = get_node()->get_logger();
    if(params_.control_joint_line.size() < 2){
        RCLCPP_ERROR(logger,"control_joint_line needs at least 2 joint names, got %zu",
            params_.control_joint_line.size());
        return controller_interface::CallbackReturn::ERROR;
    }

    std::unique_ptr<pinocchio::Model> sub_model;
    {
        std::lock_guard<std::mutex> lock(model_mtx_);
        if(!model_){
            RCLCPP_ERROR(logger,"robot model not ready when building sub arm");
            return controller_interface::CallbackReturn::ERROR;
        }
        sub_model = get_sub_arm(
            params_.control_joint_line[0],
            params_.control_joint_line[1],
            *model_);
    }

    if(!sub_model){
        RCLCPP_ERROR(logger,"failed to get sub arm model");
        return controller_interface::CallbackReturn::ERROR;
    }

    target_model_ = std::move(sub_model);
    default_target_gravity_ = target_model_->gravity;
    original_model_ = std::make_unique<pinocchio::Model>(*target_model_);
    target_data_ = std::make_unique<pinocchio::Data>(*target_model_);

    all_joint_names_ = target_model_->names;
    if(!all_joint_names_.empty()){
        all_joint_names_.erase(all_joint_names_.begin()); // remove universe joint
    }

    RCLCPP_INFO(logger,"successfully got sub arm model with %u joints",target_model_->njoints);
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::validate_gravity_tf_config(){
    auto logger = get_node()->get_logger();

    if(!params_.gravity_tf.enable){
        return controller_interface::CallbackReturn::SUCCESS;
    }

    if(params_.gravity_tf.ground_frame.empty()){
        RCLCPP_ERROR(logger,
            "gravity_tf.enable is true but gravity_tf.ground_frame is empty");
        return controller_interface::CallbackReturn::ERROR;
    }

    if(params_.gravity_tf.robot_frame.empty()){
        RCLCPP_ERROR(logger,
            "gravity_tf.enable is true but gravity_tf.robot_frame is empty");
        return controller_interface::CallbackReturn::ERROR;
    }

    if(params_.gravity_tf.update_period <= 0.0){
        RCLCPP_ERROR(logger,
            "gravity_tf.update_period must be greater than 0.0 when gravity_tf is enabled, got %.6f",
            params_.gravity_tf.update_period);
        return controller_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger,
        "gravity_tf enabled: ground_frame=%s, robot_frame=%s, update_period=%.3f s",
        params_.gravity_tf.ground_frame.c_str(),
        params_.gravity_tf.robot_frame.c_str(),
        params_.gravity_tf.update_period);
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::init_joint_sets(){
    auto logger = get_node()->get_logger();
    controlled_joint_runtimes_.clear();
    controlled_joint_name_to_model_index_map_.clear();
    joint_id_is_controlled_.clear();
    joint_id_to_controlled_index_.clear();
    joint_chain_fully_controlled_.clear();

    if(!target_model_){
        RCLCPP_ERROR(logger,"target_model_ is null when initializing joints");
        return controller_interface::CallbackReturn::ERROR;
    }

    for(const auto & joint_name : params_.control_joints){
        if(!target_model_->existJointName(joint_name)){
            RCLCPP_ERROR(logger,"control_joint %s not exist in target_model",joint_name.c_str());
            return controller_interface::CallbackReturn::ERROR;
        }
    }

    std::vector<std::string> selected_controlled_joint_names;
    if(params_.control_joints.empty()){
        selected_controlled_joint_names = target_model_->names;
        if(!selected_controlled_joint_names.empty()){
            selected_controlled_joint_names.erase(selected_controlled_joint_names.begin()); // remove universe joint
        }
    }
    else{
        selected_controlled_joint_names = params_.control_joints;
    }

    controlled_joint_runtimes_.reserve(selected_controlled_joint_names.size());
    for(const auto & joint_name : selected_controlled_joint_names){
        auto it = std::find(all_joint_names_.begin(), all_joint_names_.end(), joint_name);
        if(it == all_joint_names_.end()){
            RCLCPP_ERROR(logger,"controlled_joint %s not found in all_joint_names_", joint_name.c_str());
            return controller_interface::CallbackReturn::ERROR;
        }
        const size_t model_index = std::distance(all_joint_names_.begin(), it);
        const auto [_, inserted] = controlled_joint_name_to_model_index_map_.emplace(joint_name, model_index);
        if(!inserted){
            RCLCPP_ERROR(logger, "duplicated controlled joint name: %s", joint_name.c_str());
            return controller_interface::CallbackReturn::ERROR;
        }
        const pinocchio::JointIndex joint_id = target_model_->getJointId(joint_name);
        if(joint_id == 0){
            RCLCPP_ERROR(logger, "controlled_joint %s resolved to universe joint", joint_name.c_str());
            return controller_interface::CallbackReturn::ERROR;
        }
        if(target_model_->nvs[joint_id] != 1){
            RCLCPP_ERROR(logger,
                "controlled_joint %s has nv=%d, but rm_mit_controller only supports single-DoF joints",
                joint_name.c_str(),
                target_model_->nvs[joint_id]);
            return controller_interface::CallbackReturn::ERROR;
        }
        ControlledJointRuntime runtime;
        runtime.name = joint_name;
        runtime.model_index = model_index;
        runtime.joint_id = joint_id;
        runtime.velocity_index = static_cast<size_t>(target_model_->joints[joint_id].idx_v());
        const pinocchio::FrameIndex joint_frame_id = target_model_->getFrameId(joint_name, pinocchio::JOINT);

        std::vector<std::string> candidate_body_frame_names;
        for(pinocchio::FrameIndex frame_id = 1; frame_id < static_cast<pinocchio::FrameIndex>(target_model_->nframes); ++frame_id){
            const auto & frame = target_model_->frames[frame_id];
            if(frame.type == pinocchio::BODY &&
               frame.parentJoint == joint_id &&
               frame.parentFrame == joint_frame_id){
                candidate_body_frame_names.push_back(frame.name);
                if(runtime.anchor_body_frame_id == 0){
                    runtime.anchor_body_frame_id = frame_id;
                    runtime.anchor_body_frame_name = frame.name;
                }
            }
        }
        if(candidate_body_frame_names.size() != 1){
            std::ostringstream oss;
            for(size_t i = 0; i < candidate_body_frame_names.size(); ++i){
                if(i > 0){
                    oss << ", ";
                }
                oss << candidate_body_frame_names[i];
            }
            RCLCPP_ERROR(logger,
                "controlled_joint %s expected exactly one BODY frame child, got %zu%s%s",
                joint_name.c_str(),
                candidate_body_frame_names.size(),
                candidate_body_frame_names.empty() ? "" : ": ",
                candidate_body_frame_names.empty() ? "" : oss.str().c_str());
            return controller_interface::CallbackReturn::ERROR;
        }

        controlled_joint_runtimes_.push_back(std::move(runtime));
    }

    joint_id_is_controlled_.assign(target_model_->njoints, false);
    joint_id_to_controlled_index_.assign(target_model_->njoints, controlled_joint_runtimes_.size());
    for(const auto & joint_runtime : controlled_joint_runtimes_){
        joint_id_is_controlled_[joint_runtime.joint_id] = true;
        joint_id_to_controlled_index_[joint_runtime.joint_id] =
            static_cast<size_t>(&joint_runtime - controlled_joint_runtimes_.data());
    }

    joint_chain_fully_controlled_.assign(target_model_->njoints, false);
    joint_chain_fully_controlled_[0] = true;
    for(pinocchio::JointIndex joint_id = 1; joint_id < static_cast<pinocchio::JointIndex>(target_model_->njoints); ++joint_id){
        bool chain_ok = true;
        pinocchio::JointIndex current_joint = joint_id;
        while(current_joint > 0){
            if(target_model_->nvs[current_joint] > 0 && !joint_id_is_controlled_[current_joint]){
                chain_ok = false;
                break;
            }
            current_joint = target_model_->parents[current_joint];
        }
        joint_chain_fully_controlled_[joint_id] = chain_ok;
    }

    RCLCPP_INFO(logger,"controlled_joints:");
    for(const auto & joint_runtime : controlled_joint_runtimes_){
        RCLCPP_INFO(logger,"  %s",joint_runtime.name.c_str());
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::validate_and_prepare_control_params(){
    auto logger = get_node()->get_logger();
    const size_t dof = controlled_joint_runtimes_.size();

    if(!expand_param_vector(params_.kp, dof, "kp", logger, 0.0, false)) return controller_interface::CallbackReturn::ERROR;
    if(!expand_param_vector(params_.kd, dof, "kd", logger, 0.0, false)) return controller_interface::CallbackReturn::ERROR;
    if(!expand_param_vector(params_.DeadBand, dof, "DeadBand", logger, 0.0, false)) return controller_interface::CallbackReturn::ERROR;
    if(!expand_param_vector(params_.max_output, dof, "max_output", logger, 0.0, false)) return controller_interface::CallbackReturn::ERROR;

    if(!expand_param_vector(params_.max_effort_ff, dof, "max_effort_ff", logger, 0.0, false)) return controller_interface::CallbackReturn::ERROR;
    if(!expand_param_vector(params_.coulomb_friction, dof, "coulomb_friction", logger, 0.0, false)) return controller_interface::CallbackReturn::ERROR;
    if(!expand_param_vector(params_.viscous_friction, dof, "viscous_friction", logger, 0.0, false)) return controller_interface::CallbackReturn::ERROR;
    if(!expand_param_vector(params_.coulomb_friction_tanh_smooth_alpha, dof, "coulomb_friction_tanh_smooth_alpha", logger, 1.0, true)) return controller_interface::CallbackReturn::ERROR;
    if(!expand_param_vector(params_.enable_velocity_compensation, dof, "enable_velocity_compensation", logger, false, true)) return controller_interface::CallbackReturn::ERROR;
    has_any_velocity_compensation_ = false;
    for(size_t i=0;i<dof;++i){
        controlled_joint_runtimes_[i].enable_velocity_compensation = params_.enable_velocity_compensation[i];
        has_any_velocity_compensation_ = has_any_velocity_compensation_ || params_.enable_velocity_compensation[i];
    }
    should_compute_mass_matrix_ = params_.dob_config.enabled;

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::create_param_handles_and_pid(){
    auto logger = get_node()->get_logger();
    RCLCPP_INFO(logger,"subscribing control params on topic prefix: %s",param_topic_prefix_.c_str());

    joint_debug_publishers_.clear();
    if(params_.debug_mode){
        joint_debug_publishers_.reserve(all_joint_names_.size());
    }

    for(size_t i = 0; i < controlled_joint_runtimes_.size(); ++i){
        auto & joint_runtime = controlled_joint_runtimes_[i];
        joint_runtime.control_param = std::make_unique<JointControlParam>(
            get_node(),
            param_topic_prefix_,
            joint_runtime.name,
            params_.kp[i],
            params_.kd[i],
            params_.DeadBand[i],
            params_.max_output[i]
        );
        joint_runtime.effort_ff_max_param = std::make_unique<ChangeAbleParam>(
            get_node(),
            build_joint_param_topic(param_topic_prefix_, joint_runtime.name, "effort_ff_max"),
            params_.max_effort_ff[i]
        );
        joint_runtime.coulomb_friction_param = std::make_unique<ChangeAbleParam>(
            get_node(),
            build_joint_param_topic(param_topic_prefix_, joint_runtime.name, "coulomb_friction"),
            params_.coulomb_friction[i]
        );
        joint_runtime.viscous_friction_param = std::make_unique<ChangeAbleParam>(
            get_node(),
            build_joint_param_topic(param_topic_prefix_, joint_runtime.name, "viscous_friction"),
            params_.viscous_friction[i]
        );
        joint_runtime.coulomb_friction_tanh_smooth_alpha_param = std::make_unique<ChangeAbleParam>(
            get_node(),
            build_joint_param_topic(param_topic_prefix_, joint_runtime.name, "coulomb_friction_tanh_smooth_alpha"),
            params_.coulomb_friction_tanh_smooth_alpha[i]
        );
    }

    if(params_.debug_mode){
        for(const auto & joint_name : all_joint_names_){
            joint_debug_publishers_.emplace_back(get_node(), joint_name);
        }
    }

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::configure_mit_and_interface_index(){
    auto logger = get_node()->get_logger();
    const size_t dof = controlled_joint_runtimes_.size();
    if(!expand_param_vector(params_.mit_motor_support, dof, "mit_motor_support", logger, false, true)){
        return controller_interface::CallbackReturn::ERROR;
    }

    size_t pre_index = 0;
    for(size_t i=0;i<dof;++i){
        auto & joint_runtime = controlled_joint_runtimes_[i];
        joint_runtime.command_interface_start_index = pre_index;
        joint_runtime.mit_motor_support = _is_mit_motor_supported(i);
        if(joint_runtime.mit_motor_support){
            pre_index += WRITE_MIT_INTERFACE_SIZE;
        }
        else{
            pre_index += WRITE_NO_MIT_INTERFACE_SIZE;
        }
    }
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::setup_comm_channels(){
    auto logger = get_node()->get_logger();

    watch_dog_ = std::make_shared<Watchdog>(params_.time_out);
    RCLCPP_INFO(logger,"Watchdog timeout set to %.3f seconds",params_.time_out);

    debug_mode_ = params_.debug_mode;
    RCLCPP_INFO(logger,"Debug mode is %s", debug_mode_ ? "enabled" : "disabled");

    std::string command_topic = params_.command_topic;
    if(command_topic.empty()){
        command_topic = std::string(get_node()->get_name()) + "/command";
    }
    RCLCPP_INFO(logger,"subscribing command on topic: %s", command_topic.c_str());

    cartesian_force_topic_ = params_.cartesian_force_topic;
    if(cartesian_force_topic_.empty()){
        cartesian_force_topic_ = "~/cartesian_force_command";
    }
    RCLCPP_INFO(logger,"configured cartesian force command topic: %s", cartesian_force_topic_.c_str());

    chained_command_buffer_.initRT(nullptr);
    if(!params_.chainable){
        chained_mode_ = false;
        RCLCPP_INFO(logger,"RMMitController is not in chainable mode");
        set_chained_mode(false);
        chained_command_subscriber_ = get_node()->create_subscription<rm_controller_interface::msg::JointsTargetCommand>(
            command_topic,
            1,
            std::bind(&RMMitController::chained_command_callback, this, std::placeholders::_1));
    }
    else{
        chained_mode_ = true;
        RCLCPP_INFO(logger,"RMMitController is in chainable mode");
    }

    current_control_mode_ = string_to_mit_controller_mode(params_.init_control_model);
    RCLCPP_INFO(logger,"initial control model: %s", mit_controller_mode_to_string(current_control_mode_).c_str());
    if(current_control_mode_ == MITControllerMode::UNDEFINED){
        RCLCPP_ERROR(logger,"initial control model is UNDEFINED");
        return controller_interface::CallbackReturn::ERROR;
    }

    std::string service_name = params_.control_model_change_service;
    if(service_name.empty()){
        service_name = std::string(get_node()->get_name()) + "/change_control_model";
    }
    RCLCPP_INFO(logger,"creating control model change service: %s",service_name.c_str());
    control_model_change_service_ = get_node()->create_service<rm_controller_interface::srv::MITControllerModelChange>(
        service_name,
        std::bind(
            &RMMitController::control_model_change_service_callback,
            this,
            std::placeholders::_1,
            std::placeholders::_2
        )
    );

    dynamic_load_config_service_ = get_node()->create_service<rm_controller_interface::srv::DynamicLoadConfig>(
        std::string(get_node()->get_name()) + "/dynamic_load_config",
        std::bind(
            &RMMitController::dynamic_load_config_callback,
            this,
            std::placeholders::_1,
            std::placeholders::_2
        )
    );

    clean_model_subscriber_ = get_node()->create_subscription<std_msgs::msg::Bool>(
        std::string(get_node()->get_name()) + "/clean_model",
        1,
        std::bind(&RMMitController::clean_model_callback, this, std::placeholders::_1)
    );

    cartesian_force_subscriber_ =
        get_node()->create_subscription<rm_controller_interface::msg::JointCartesianForceCommand>(
            cartesian_force_topic_,
            1,
            std::bind(
                &RMMitController::cartesian_force_command_callback,
                this,
                std::placeholders::_1));

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RMMitController::initialize_runtime_state(){
    auto logger = get_node()->get_logger();

    state_p_ = Eigen::VectorXd::Zero(target_model_->nq);
    state_v_ = Eigen::VectorXd::Zero(target_model_->nq);
    state_e_ = Eigen::VectorXd::Zero(target_model_->nq);
    ref_p_ = Eigen::VectorXd::Zero(target_model_->nq);
    ref_v_ = Eigen::VectorXd::Zero(target_model_->nq);
    ref_e_ = Eigen::VectorXd::Zero(target_model_->nq);

    M_diag_ = Eigen::VectorXd::Zero(target_model_->nq);
    nonlinear_effects_ = Eigen::VectorXd::Zero(target_model_->nq);
    tau_command_previous_ = Eigen::VectorXd::Zero(controlled_joint_runtimes_.size());
    cartesian_force_jacobian_.resize(6, target_model_->nv);
    cartesian_force_jacobian_.setZero();
    tau_model_extra_ = Eigen::VectorXd::Zero(target_model_->nv);
    extra_tau_controlled_ = Eigen::VectorXd::Zero(controlled_joint_runtimes_.size());
    safe_restore_mode_.store(false);
    motor_enabled_.store(false);
    previous_motor_disabled_ = true;
    motor_disable_frame_counts_.assign(controlled_joint_runtimes_.size(), 0);
    joint_motor_disabled_.assign(controlled_joint_runtimes_.size(), false);
    gravity_tf_last_valid_ = false;

    GravityTfRuntimeState gravity_tf_state;
    gravity_tf_state.has_valid_transform = false;
    gravity_tf_state.gravity_linear = {
        default_target_gravity_.linear()(0),
        default_target_gravity_.linear()(1),
        default_target_gravity_.linear()(2)
    };
    gravity_tf_state_buffer_.initRT(gravity_tf_state);
    cartesian_force_state_buffer_.initRT(CartesianForceRuntimeState{});

    gravity_tf_refresh_timer_.reset();
    tf2_listener_.reset();
    tf2_buffer_.reset();
    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(get_node()->get_clock());
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
    if(params_.gravity_tf.enable){
        const auto timer_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(params_.gravity_tf.update_period));
        gravity_tf_refresh_timer_ = get_node()->create_wall_timer(
            timer_period,
            std::bind(&RMMitController::refresh_gravity_tf_cache_callback, this)
        );
        refresh_gravity_tf_cache();
        RCLCPP_INFO(logger,
            "gravity_tf refresh timer started with period %.3f s",
            params_.gravity_tf.update_period);
    }

    control_model_raw_publisher_ = get_node()->create_publisher<std_msgs::msg::String>(
        CONTROL_MODEL_PUBLISHER_TOPIC,
        1
    );
    control_model_publisher_ =
        std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::String>>(control_model_raw_publisher_);
    control_model_msg_mode_ = MITControllerMode::UNDEFINED;
    has_active_control_model_subscriber_cache_.store(false, std::memory_order_relaxed);
    RCLCPP_INFO(logger,"publishing control model on topic: %s",CONTROL_MODEL_PUBLISHER_TOPIC.c_str());

    return controller_interface::CallbackReturn::SUCCESS;
}

void RMMitController::clear_cartesian_force_request(){
    cartesian_force_state_buffer_.writeFromNonRT(CartesianForceRuntimeState{});
}

void RMMitController::refresh_gravity_tf_cache(){
    if(!params_.gravity_tf.enable){
        return;
    }

    GravityTfRuntimeState next_state;
    next_state.has_valid_transform = false;
    next_state.gravity_linear = {
        default_target_gravity_.linear()(0),
        default_target_gravity_.linear()(1),
        default_target_gravity_.linear()(2)
    };

    if(!tf2_buffer_){
        gravity_tf_state_buffer_.writeFromNonRT(next_state);
        return;
    }

    try{
        const auto transform = tf2_buffer_->lookupTransform(
            params_.gravity_tf.robot_frame,
            params_.gravity_tf.ground_frame,
            rclcpp::Time(0),
            rclcpp::Duration::from_seconds(0.0));
        next_state.gravity_linear = compute_gravity_vector_in_robot_frame(transform);
        next_state.has_valid_transform = true;
    }
    catch(const tf2::TransformException & e){
        if(gravity_tf_last_valid_){
            RCLCPP_WARN(get_node()->get_logger(),
                "gravity_tf lost transform from %s to %s, fallback to default gravity: %s",
                params_.gravity_tf.ground_frame.c_str(),
                params_.gravity_tf.robot_frame.c_str(),
                e.what());
        }
    }

    gravity_tf_state_buffer_.writeFromNonRT(next_state);

    if(next_state.has_valid_transform && !gravity_tf_last_valid_){
        RCLCPP_INFO(get_node()->get_logger(),
            "gravity_tf acquired transform from %s to %s",
            params_.gravity_tf.ground_frame.c_str(),
            params_.gravity_tf.robot_frame.c_str());
    }

    gravity_tf_last_valid_ = next_state.has_valid_transform;
}

void RMMitController::apply_gravity_tf_locked(){
    if(!target_model_){
        return;
    }

    if(!params_.gravity_tf.enable){
        target_model_->gravity = default_target_gravity_;
        return;
    }

    const auto * gravity_tf_state = gravity_tf_state_buffer_.readFromRT();
    if(!gravity_tf_state || !gravity_tf_state->has_valid_transform){
        target_model_->gravity = default_target_gravity_;
        return;
    }

    target_model_->gravity.linear() << gravity_tf_state->gravity_linear[0],
        gravity_tf_state->gravity_linear[1],
        gravity_tf_state->gravity_linear[2];
    target_model_->gravity.angular() = default_target_gravity_.angular();
}

std::array<double, 3> RMMitController::compute_gravity_vector_in_robot_frame(
    const geometry_msgs::msg::TransformStamped & tf) const{
    tf2::Quaternion rotation;
    tf2::fromMsg(tf.transform.rotation, rotation);

    if(rotation.length2() == 0.0){
        return {
            default_target_gravity_.linear()(0),
            default_target_gravity_.linear()(1),
            default_target_gravity_.linear()(2)
        };
    }

    rotation.normalize();
    const double gravity_norm = default_target_gravity_.linear().norm();
    const tf2::Vector3 gravity_ground(0.0, 0.0, -gravity_norm);
    const tf2::Vector3 gravity_robot = tf2::quatRotate(rotation, gravity_ground);
    return {gravity_robot.x(), gravity_robot.y(), gravity_robot.z()};
}

bool RMMitController::config_safe_restore_model(){
    auto logger = get_node()->get_logger();
    const size_t dof = controlled_joint_runtimes_.size();

    auto validate_ratio = [&logger](double ratio, const std::string & ratio_name) -> bool {
        if(ratio > 1.0){
            RCLCPP_ERROR(logger, "%s must be in [0, 1] when enabled, got %.6f",
                ratio_name.c_str(), ratio);
            return false;
        }
        return true;
    };

    auto validate_and_expand_param = [this, dof, &logger](
        std::vector<double> & param,
        const std::string & param_name,
        double default_value) -> bool {
        return expand_param_vector(param, dof, param_name, logger, default_value, true);
    };

    auto print_param_vector = [this, &logger](const std::vector<double> & param, const std::string & param_name) {
        RCLCPP_INFO(logger,"%s:", param_name.c_str());
        for(size_t i = 0; i < param.size(); ++i){
            RCLCPP_INFO(logger, "  joint %s: %.6f", controlled_joint_runtimes_[i].name.c_str(), param[i]);
        }
    };

    if(!validate_ratio(params_.safe_restore_mode.kp_ratio, "safe_restore_mode.kp_ratio")){
        return false;
    }
    if(!validate_ratio(params_.safe_restore_mode.kd_ratio, "safe_restore_mode.kd_ratio")){
        return false;
    }

    if(!validate_and_expand_param(params_.safe_restore_mode.kp, "safe_restore_mode.kp", 0.0)){
        return false;
    }
    if(!validate_and_expand_param(params_.safe_restore_mode.kd, "safe_restore_mode.kd", 0.0)){
        return false;
    }
    if(!validate_and_expand_param(params_.safe_restore_mode.trigger_threshold, "safe_restore_mode.trigger_threshold", 0.5)){
        return false;
    }
    // 恢复阈值：默认空则用 trigger_threshold 回退（退化为单阈值模式），
    // 显式指定时形成施密特迟滞（restore_threshold < trigger_threshold）
    if(!validate_and_expand_param(params_.safe_restore_mode.restore_threshold, "safe_restore_mode.restore_threshold", -1.0)){
        return false;
    }
    {
        // 如果显式指定了 restore_threshold，检查并保证 restore_threshold <= trigger_threshold
        bool has_restore = false;
        for(size_t i = 0; i < dof; ++i){
            if(params_.safe_restore_mode.restore_threshold[i] >= 0.0){
                has_restore = true;
                break;
            }
        }
        if(has_restore){
            for(size_t i = 0; i < dof; ++i){
                const double restore_val = params_.safe_restore_mode.restore_threshold[i];
                const double trigger_val = params_.safe_restore_mode.trigger_threshold[i];
                if(restore_val < 0.0){
                    params_.safe_restore_mode.restore_threshold[i] = trigger_val; // 回退到单阈值
                }
                else if(restore_val > trigger_val){
                    RCLCPP_WARN(logger,
                        "safe_restore_mode.restore_threshold[%zu] (%.6f) > trigger_threshold[%zu] (%.6f), "
                        "clamping to trigger_threshold",
                        i, restore_val, i, trigger_val);
                    params_.safe_restore_mode.restore_threshold[i] = trigger_val;
                }
            }
        }
        else{
            // 未显式配置 restore_threshold 时，退化到单阈值模式：
            // 进入和退出均使用 trigger_threshold
            for(size_t i = 0; i < dof; ++i){
                params_.safe_restore_mode.restore_threshold[i] = params_.safe_restore_mode.trigger_threshold[i];
            }
        }
    }
    if(!validate_and_expand_param(params_.motor_enable_threshold, "motor_enable_threshold", 0.0)){
        return false;
    }

    std::vector<double> initial_safe_restore_kp = params_.safe_restore_mode.kp;
    std::vector<double> initial_safe_restore_kd = params_.safe_restore_mode.kd;
    if(params_.safe_restore_mode.kp_ratio >= 0.0){
        for(size_t i = 0; i < dof; ++i){
            initial_safe_restore_kp[i] = params_.kp[i] * params_.safe_restore_mode.kp_ratio;
        }
    }
    if(params_.safe_restore_mode.kd_ratio >= 0.0){
        for(size_t i = 0; i < dof; ++i){
            initial_safe_restore_kd[i] = params_.kd[i] * params_.safe_restore_mode.kd_ratio;
        }
    }

    print_param_vector(initial_safe_restore_kp, "safe_restore_mode.kp");
    print_param_vector(initial_safe_restore_kd, "safe_restore_mode.kd");
    print_param_vector(params_.safe_restore_mode.trigger_threshold, "safe_restore_mode.trigger_threshold");
    print_param_vector(params_.safe_restore_mode.restore_threshold, "safe_restore_mode.restore_threshold");
    print_param_vector(params_.motor_enable_threshold, "motor_enable_threshold");
    RCLCPP_INFO(
        logger,
        "motor_disable_confirm_frames: %lld",
        static_cast<long long>(params_.motor_disable_confirm_frames));

    for(size_t i = 0; i < dof; ++i){
        auto & joint_runtime = controlled_joint_runtimes_[i];
        joint_runtime.safe_restore_kp_param = std::make_unique<ChangeAbleParam>(
            get_node(),
            build_joint_param_topic(param_topic_prefix_, joint_runtime.name, "safe_restore_kp"),
            initial_safe_restore_kp[i]
        );
        joint_runtime.safe_restore_kd_param = std::make_unique<ChangeAbleParam>(
            get_node(),
            build_joint_param_topic(param_topic_prefix_, joint_runtime.name, "safe_restore_kd"),
            initial_safe_restore_kd[i]
        );
        joint_runtime.safe_restore_trigger_threshold = params_.safe_restore_mode.trigger_threshold[i];
        joint_runtime.safe_restore_restore_threshold = params_.safe_restore_mode.restore_threshold[i];
        joint_runtime.motor_enable_threshold = params_.motor_enable_threshold[i];
    }

    safe_restore_enabled_.store(params_.safe_restore_mode.enable);
    safe_restore_mode_.store(false);
    motor_enabled_.store(false);
    previous_motor_disabled_ = true;
    motor_disable_frame_counts_.assign(dof, 0);
    joint_motor_disabled_.assign(dof, false);

    RCLCPP_INFO(logger, "safe restore mode is %s", safe_restore_enabled_.load() ? "enabled" : "disabled");
    RCLCPP_INFO(logger, "creating safe restore service: %s", SAFE_RESTORE_MODE_CHANGE_SERVICE_NAME.c_str());
    safe_restore_mode_change_service_ = get_node()->create_service<std_srvs::srv::SetBool>(
        SAFE_RESTORE_MODE_CHANGE_SERVICE_NAME,
        std::bind(
            &RMMitController::safe_restore_mode_change_service_callback,
            this,
            std::placeholders::_1,
            std::placeholders::_2)
    );

    return true;
}

bool RMMitController::config_disturbance_observers(){

    if(!params_.dob_config.enabled){
        should_compute_mass_matrix_ = false;
        RCLCPP_INFO(get_node()->get_logger(),"disturbance observer is disabled, skipping config_disturbance_observers");
        for(auto & joint_runtime : controlled_joint_runtimes_){
            joint_runtime.disturbance_observer.reset();
        }
        return true;
    }
    should_compute_mass_matrix_ = true;
    RCLCPP_INFO(get_node()->get_logger(),"configuring disturbance observers");

    size_t dof = controlled_joint_runtimes_.size();

    // 填充 params_.dob_config.g_bw 和 params_.dob_config.dob_output_limit
    auto validate_and_expand_dob_param = [this, dof](std::vector<double>& param, const std::string& param_name) -> bool {
        if(param.size() != dof && param.size() != 0 && param.size() != 1){
            RCLCPP_ERROR(get_node()->get_logger(),"%s size must be equal to controlled_joints size or 1", param_name.c_str());
            RCLCPP_ERROR(get_node()->get_logger(),"controlled_joints size: %zu, %s size: %zu",
                controlled_joint_runtimes_.size(), param_name.c_str(), param.size());
            return false;
        }
        if(param.size() == 0){
            param = std::vector<double>(dof, 0.0);
        }
        else if(param.size() == 1){
            double value = param[0];
            param = std::vector<double>(dof, value);
        }
        // 输出参数值
        RCLCPP_INFO(get_node()->get_logger(),"%s:", param_name.c_str());
        for(size_t i = 0; i < dof; ++i){
            RCLCPP_INFO(get_node()->get_logger(),"  joint %s: %.6f",
                controlled_joint_runtimes_[i].name.c_str(),
                param[i]);
        }
        return true;
    };

    if(!validate_and_expand_dob_param(params_.dob_config.g_bw, "dob_config.g_bw")){
        return false;
    }

    if(!validate_and_expand_dob_param(params_.dob_config.dob_output_limit, "dob_config.dob_output_limit")){
        return false;
    }

    for(size_t i=0;i<dof;++i){
        controlled_joint_runtimes_[i].disturbance_observer = std::make_unique<DisturbanceObserver>(
            get_node(),
            param_topic_prefix_,
            controlled_joint_runtimes_[i].name,
            1.0 / static_cast<double>(get_update_rate()),
            params_.dob_config.g_bw[i],
            params_.dob_config.dob_output_limit[i],
            params_.debug_mode
        );
    }

    return true;
}

controller_interface::InterfaceConfiguration RMMitController::command_interface_configuration() const{
    RCLCPP_INFO(get_node()->get_logger(),"configuring write command interface");

    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for(size_t i = 0; i < controlled_joint_runtimes_.size(); ++i){
        const auto & joint_runtime = controlled_joint_runtimes_[i];
        if(_is_mit_motor_supported(i)){
            config.names.push_back(joint_runtime.name + "/position_des");
            config.names.push_back(joint_runtime.name + "/velocity_des");
            config.names.push_back(joint_runtime.name + "/torque_ff");
            config.names.push_back(joint_runtime.name + "/kp");
            config.names.push_back(joint_runtime.name + "/kd");
        }
        else{
            config.names.push_back(joint_runtime.name + "/effort");
        }
    }

    return config;
}

controller_interface::InterfaceConfiguration RMMitController::state_interface_configuration() const{
    RCLCPP_INFO(get_node()->get_logger(),"configuring read state interface");
    
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for(auto & i : all_joint_names_){
        config.names.push_back(i + "/position");
        config.names.push_back(i + "/velocity");
        config.names.push_back(i + "/effort");
    }

    return config;
}

std::vector<hardware_interface::CommandInterface> RMMitController::on_export_reference_interfaces(){
    RCLCPP_INFO(get_node()->get_logger(),"exporting reference interfaces");

    reference_interfaces_.resize(controlled_joint_runtimes_.size()*2);

    std::vector<hardware_interface::CommandInterface> interfaces;

    for(size_t i=0;i<controlled_joint_runtimes_.size();++i){
        const std::string & joint_name = controlled_joint_runtimes_[i].name;
        interfaces.push_back(
            hardware_interface::CommandInterface(
                std::string(this->get_node()->get_name()),
                joint_name + "/position",
                &reference_interfaces_[i*2]
            )
        );
        interfaces.push_back(
            hardware_interface::CommandInterface(
                std::string(this->get_node()->get_name()),
                joint_name + "/velocity",
                &reference_interfaces_[i*2+1]
            )
        );
    }

    return interfaces;
}

std::vector<hardware_interface::StateInterface> RMMitController::on_export_state_interfaces(){
    RCLCPP_INFO(get_node()->get_logger(),"exporting state interfaces");

    std::vector<hardware_interface::StateInterface> interfaces;
    return interfaces;
}

bool RMMitController::_is_mit_motor_supported(size_t controlled_index) const{
    if(params_.mit_motor_support.empty()){
        return false;
    }
    if(params_.mit_motor_support.size() == 1){
        return params_.mit_motor_support.front();
    }
    if(controlled_index < params_.mit_motor_support.size()){
        return params_.mit_motor_support[controlled_index];
    }
    return false;
}

} // namespace RM_hardware_interface
