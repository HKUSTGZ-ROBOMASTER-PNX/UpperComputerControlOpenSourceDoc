#include "rm_custom_ik_controller/rm_custom_ik_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>

#include "rclcpp/create_timer.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/exceptions.h"

#include "rm_custom_ik_controller/target_dedup_state.hpp"
#include "rm_custom_ik_controller/tip_link_policy.hpp"

namespace rm_custom_ik_controller
{

namespace
{

std::string join_strings(const std::vector<std::string> & values)
{
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < values.size(); ++i) {
        oss << values[i];
        if (i + 1 < values.size()) {
            oss << ", ";
        }
    }
    oss << "]";
    return oss.str();
}

bool pose_to_isometry(const geometry_msgs::msg::Pose & pose, Eigen::Isometry3d & transform)
{
    if (!std::isfinite(pose.position.x) ||
        !std::isfinite(pose.position.y) ||
        !std::isfinite(pose.position.z) ||
        !std::isfinite(pose.orientation.x) ||
        !std::isfinite(pose.orientation.y) ||
        !std::isfinite(pose.orientation.z) ||
        !std::isfinite(pose.orientation.w))
    {
        return false;
    }

    transform = Eigen::Isometry3d::Identity();
    transform.translation().x() = pose.position.x;
    transform.translation().y() = pose.position.y;
    transform.translation().z() = pose.position.z;

    Eigen::Quaterniond q(
        pose.orientation.w,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z);
    const double q_norm = q.norm();
    if (!std::isfinite(q_norm) || q_norm <= std::numeric_limits<double>::epsilon()) {
        return false;
    }
    q.normalize();

    transform.linear() = q.toRotationMatrix();
    return transform.matrix().allFinite();
}

geometry_msgs::msg::Pose isometry_to_pose(const Eigen::Isometry3d & transform)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = transform.translation().x();
    pose.position.y = transform.translation().y();
    pose.position.z = transform.translation().z();

    Eigen::Quaterniond q(transform.linear());
    q.normalize();
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    return pose;
}

}  // namespace

RmCustomIkController::RmCustomIkController(const rclcpp::NodeOptions & options)
: Node("rm_custom_ik_controller", options)
{
    load_parameters();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        joint_state_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&RmCustomIkController::joint_state_callback, this, std::placeholders::_1));

    jump_protection_toggle_sub_ = create_subscription<std_msgs::msg::Bool>(
        jump_protection_toggle_topic_,
        rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            if (!msg) {
                return;
            }
            enable_jump_protection_.store(msg->data);
            RCLCPP_INFO(
                get_logger(),
                "Jump protection toggled via topic '%s': %s",
                jump_protection_toggle_topic_.c_str(),
                msg->data ? "enabled" : "disabled");
        });

    trajectory_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        trajectory_topic_,
        rclcpp::QoS(10));

    publish_loop_toggle_srv_ = create_service<std_srvs::srv::SetBool>(
        publish_loop_toggle_service_,
        [this](
            const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
            std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
            enable_publish_loop_.store(request->data);
            response->success = true;
            response->message =
                request->data ? "publish loop enabled" : "publish loop disabled";
            RCLCPP_INFO(
                get_logger(),
                "Publish loop %s by service '%s'",
                request->data ? "enabled" : "disabled",
                publish_loop_toggle_service_.c_str());
        });

    timer_ = rclcpp::create_timer(
        this,
        get_clock(),
        rclcpp::Duration::from_seconds(publish_period_),
        std::bind(&RmCustomIkController::timer_callback, this));

    next_moveit_init_time_ = now();

    RCLCPP_INFO(
        get_logger(),
        "RmCustomIkController initialized. target_frame=%s, base_frame=%s, move_group=%s, tip_link=%s, traj_topic=%s, mode=%s, publish_rate=%.2fHz, publish_loop=%s, loop_toggle_service=%s, jump_protection=%s, jump_max_delta=%.3f, jump_toggle_topic=%s",
        target_frame_.c_str(),
        base_frame_.c_str(),
        move_group_name_.c_str(),
        tip_link_.c_str(),
        trajectory_topic_.c_str(),
        trajectory_mode_name_.c_str(),
        publish_rate_,
        enable_publish_loop_.load() ? "enabled" : "disabled",
        publish_loop_toggle_service_.c_str(),
        enable_jump_protection_.load() ? "enabled" : "disabled",
        jump_protection_max_delta_,
        jump_protection_toggle_topic_.c_str());
}

void RmCustomIkController::load_parameters()
{
    try {
        param_listener_ = std::make_shared<ParamListener>(get_node_parameters_interface());
        params_ = param_listener_->get_params();
    } catch (const std::exception & e) {
        throw std::runtime_error(std::string("failed to init/get parameters: ") + e.what());
    }

    base_frame_ = params_.base_frame;
    target_frame_ = params_.target_frame;
    move_group_name_ = params_.move_group_name;
    configured_tip_link_ = params_.tip_link;
    tip_link_ = configured_tip_link_;
    joint_state_topic_ = params_.joint_state_topic;
    trajectory_topic_ = params_.trajectory_topic;
    publish_loop_toggle_service_ = params_.publish_loop_toggle_service;
    jump_protection_toggle_topic_ = params_.jump_protection_toggle_topic;
    robot_description_param_ = params_.robot_description_param;
    trajectory_mode_name_ = params_.trajectory_mode;

    publish_rate_ = params_.publish_rate;
    trajectory_duration_ = params_.trajectory_duration;
    ik_timeout_ = params_.ik_timeout;
    tf_lookup_timeout_ = params_.tf_lookup_timeout;
    joint_delta_threshold_ = params_.joint_delta_threshold;
    target_pose_position_threshold_ = params_.target_pose_position_threshold;
    target_pose_orientation_threshold_ = params_.target_pose_orientation_threshold;
    ik_attempts_ = static_cast<int>(params_.ik_attempts);
    suppress_duplicate_target_stamp_ = params_.suppress_duplicate_target_stamp;
    disable_redundant_target_check_ = params_.disable_redundant_target_check;
    enable_random_ik_seed_retry_ = params_.enable_random_ik_seed_retry;
    enable_jump_protection_.store(params_.enable_jump_protection);
    jump_protection_max_delta_ = params_.jump_protection_max_delta;
    enable_publish_loop_.store(params_.auto_start);
    moveit_init_retry_initial_ = params_.moveit_init_retry_initial;
    moveit_init_retry_max_ = params_.moveit_init_retry_max;

    if (trajectory_mode_name_ != "single_point") {
        throw std::runtime_error(
            "trajectory_mode currently only supports 'single_point', got: " + trajectory_mode_name_);
    }

    if (base_frame_.empty()) {
        throw std::runtime_error("base_frame must not be empty");
    }
    if (target_frame_.empty()) {
        throw std::runtime_error("target_frame must not be empty");
    }
    if (move_group_name_.empty()) {
        throw std::runtime_error("move_group_name must not be empty");
    }
    if (joint_state_topic_.empty()) {
        throw std::runtime_error("joint_state_topic must not be empty");
    }
    if (trajectory_topic_.empty()) {
        throw std::runtime_error("trajectory_topic must not be empty");
    }
    if (publish_loop_toggle_service_.empty()) {
        throw std::runtime_error("publish_loop_toggle_service must not be empty");
    }
    if (jump_protection_toggle_topic_.empty()) {
        throw std::runtime_error("jump_protection_toggle_topic must not be empty");
    }
    if (robot_description_param_.empty()) {
        throw std::runtime_error("robot_description_param must not be empty");
    }
    if (moveit_init_retry_max_ < moveit_init_retry_initial_) {
        throw std::runtime_error("moveit_init_retry_max must be >= moveit_init_retry_initial");
    }
    if (suppress_duplicate_target_stamp_) {
        RCLCPP_WARN(
            get_logger(),
            "Parameter 'suppress_duplicate_target_stamp' is deprecated in controller flow and currently ignored.");
    }

    publish_period_ = 1.0 / publish_rate_;

    const double worst_case_loop =
        tf_lookup_timeout_ + ik_timeout_ * static_cast<double>(ik_attempts_);
    if (worst_case_loop > publish_period_) {
        RCLCPP_WARN(
            get_logger(),
            "Configured loop may exceed period: worst_case=%.4fs > period=%.4fs. Consider lowering publish_rate or IK timeout/attempts.",
            worst_case_loop,
            publish_period_);
    }
}

bool RmCustomIkController::init_moveit()
{
    if (moveit_initialized_) {
        return true;
    }

    auto node_ptr = std::dynamic_pointer_cast<rclcpp::Node>(shared_from_this());
    if (!node_ptr) {
        RCLCPP_ERROR(get_logger(), "Failed to get node shared_ptr for RobotModelLoader");
        return false;
    }

    try {
        robot_model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(
            node_ptr,
            robot_description_param_,
            true);
    } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "RobotModelLoader construction failed: %s", e.what());
        return false;
    }

    robot_model_ = robot_model_loader_->getModel();
    if (!robot_model_) {
        RCLCPP_ERROR(
            get_logger(),
            "Failed to load robot model from parameter '%s'",
            robot_description_param_.c_str());
        return false;
    }

    joint_model_group_ = robot_model_->getJointModelGroup(move_group_name_);
    if (!joint_model_group_) {
        const auto group_names = robot_model_->getJointModelGroupNames();
        RCLCPP_ERROR(
            get_logger(),
            "Move group '%s' does not exist. Available groups: %s",
            move_group_name_.c_str(),
            join_strings(group_names).c_str());
        return false;
    }

    joint_names_ = joint_model_group_->getVariableNames();
    if (joint_names_.empty()) {
        RCLCPP_ERROR(get_logger(), "Joint model group '%s' has no variables", move_group_name_.c_str());
        return false;
    }

    TipIkContext tip_ik_context;
    std::string tip_resolution_error;
    if (!resolve_tip_ik_context(tip_ik_context, tip_resolution_error))
    {
        const auto & link_names = joint_model_group_->getLinkModelNames();
        RCLCPP_ERROR(
            get_logger(),
            "tip_link '%s' is invalid for group '%s': %s. Group links: %s. End-effector tips from SRDF: %s",
            tip_ik_context.tip_link.c_str(),
            move_group_name_.c_str(),
            tip_resolution_error.c_str(),
            join_strings(link_names).c_str(),
            join_strings(tip_ik_context.eef_tips).c_str());
        return false;
    }

    if (!joint_model_group_->canSetStateFromIK(tip_ik_context.ik_tip_link)) {
        RCLCPP_ERROR(
            get_logger(),
            "Resolved IK tip '%s' is not IK-supported for group '%s' (configured tip='%s')",
            tip_ik_context.ik_tip_link.c_str(),
            move_group_name_.c_str(),
            tip_ik_context.tip_link.c_str());
        return false;
    }

    if (tip_ik_context.ik_tip_link != tip_ik_context.tip_link) {
        const auto & offset_translation = tip_ik_context.ik_tip_to_tip_link.translation();
        RCLCPP_INFO(
            get_logger(),
            "tip_link '%s' mapped to IK tip '%s' via fixed chain %s (offset xyz=[%.6f, %.6f, %.6f])",
            tip_ik_context.tip_link.c_str(),
            tip_ik_context.ik_tip_link.c_str(),
            join_strings(tip_ik_context.ik_chain_links).c_str(),
            offset_translation.x(),
            offset_translation.y(),
            offset_translation.z());
    }

    tip_link_ = tip_ik_context.tip_link;
    ik_tip_link_ = tip_ik_context.ik_tip_link;
    ik_tip_to_tip_link_ = tip_ik_context.ik_tip_to_tip_link;

    moveit_initialized_ = true;

    RCLCPP_INFO(
        get_logger(),
        "MoveIt IK initialized. robot_description=%s, group=%s, tip=%s, ik_tip=%s, joints=%s",
        robot_description_param_.c_str(),
        move_group_name_.c_str(),
        tip_link_.c_str(),
        ik_tip_link_.c_str(),
        join_strings(joint_names_).c_str());

    return true;
}

bool RmCustomIkController::resolve_tip_ik_context(
    TipIkContext & context,
    std::string & error_message) const
{
    context = TipIkContext{};
    error_message.clear();

    const auto & link_names = joint_model_group_->getLinkModelNames();
    joint_model_group_->getEndEffectorTips(context.eef_tips);

    RCLCPP_INFO(
        get_logger(),
        "Move group '%s' end-effector name from SRDF: %s",
        move_group_name_.c_str(),
        joint_model_group_->getEndEffectorName().c_str());
    RCLCPP_INFO(
        get_logger(),
        "End-effector tips for group '%s' from SRDF: %s",
        move_group_name_.c_str(),
        join_strings(context.eef_tips).c_str());

    std::string srdf_unique_tip_link;
    const auto * only_tip = joint_model_group_->getOnlyOneEndEffectorTip();
    if (only_tip) {
        srdf_unique_tip_link = only_tip->getName();
    }

    const TipLinkSelectionResult tip_selection =
        select_tip_link(configured_tip_link_, srdf_unique_tip_link, link_names);
    if (!tip_selection.valid) {
        error_message = "move group has no candidate tip links";
        return false;
    }

    context.tip_link = tip_selection.tip_link;
    if (tip_selection.selected_from_srdf_unique_tip) {
        RCLCPP_INFO(
            get_logger(),
            "tip_link is empty, auto-selected end-effector tip '%s' from SRDF for group '%s'",
            context.tip_link.c_str(),
            move_group_name_.c_str());
    } else if (tip_selection.selected_from_group_tail_fallback) {
        RCLCPP_INFO(
            get_logger(),
            "tip_link is empty, fallback to group tail link '%s' for group '%s'",
            context.tip_link.c_str(),
            move_group_name_.c_str());
    }

    if (robot_model_->getLinkModel(context.tip_link) == nullptr) {
        std::ostringstream oss;
        oss << "tip_link '" << context.tip_link << "' does not exist in robot model '"
            << robot_model_->getName() << "'";
        error_message = oss.str();
        return false;
    }

    return resolve_ik_tip_link_and_offset(
        context.tip_link,
        context.ik_tip_link,
        context.ik_tip_to_tip_link,
        context.ik_chain_links,
        error_message);
}

bool RmCustomIkController::resolve_ik_tip_link_and_offset(
    const std::string & resolved_tip_link,
    std::string & resolved_ik_tip_link,
    Eigen::Isometry3d & ik_tip_to_tip_link,
    std::vector<std::string> & chain_links,
    std::string & error_message) const
{
    resolved_ik_tip_link.clear();
    ik_tip_to_tip_link = Eigen::Isometry3d::Identity();
    chain_links.clear();
    error_message.clear();

    const moveit::core::LinkModel * current_link = robot_model_->getLinkModel(resolved_tip_link);
    if (!current_link) {
        error_message = "tip does not exist in robot model";
        return false;
    }

    std::vector<std::string> reverse_chain_links;
    reverse_chain_links.push_back(current_link->getName());

    while (current_link && !joint_model_group_->hasLinkModel(current_link->getName())) {
        const moveit::core::JointModel * parent_joint = current_link->getParentJointModel();
        const moveit::core::LinkModel * parent_link = current_link->getParentLinkModel();
        if (!parent_joint || !parent_link) {
            std::ostringstream oss;
            oss << "cannot reach group links from tip '" << resolved_tip_link << "'";
            error_message = oss.str();
            return false;
        }

        if (parent_joint->getType() != moveit::core::JointModel::FIXED) {
            std::ostringstream oss;
            oss << "link chain from tip to group contains non-fixed joint '"
                << parent_joint->getName() << "'";
            error_message = oss.str();
            return false;
        }

        ik_tip_to_tip_link = current_link->getJointOriginTransform() * ik_tip_to_tip_link;
        current_link = parent_link;
        reverse_chain_links.push_back(current_link->getName());
    }

    if (!current_link) {
        error_message = "failed to resolve ancestor link inside move group";
        return false;
    }

    resolved_ik_tip_link = current_link->getName();
    chain_links.assign(reverse_chain_links.rbegin(), reverse_chain_links.rend());
    return true;
}

bool RmCustomIkController::build_ik_target_pose(
    const geometry_msgs::msg::Pose & tip_target_pose,
    geometry_msgs::msg::Pose & ik_tip_target_pose) const
{
    if (ik_tip_link_.empty()) {
        return false;
    }

    Eigen::Isometry3d base_to_tip_target = Eigen::Isometry3d::Identity();
    if (!pose_to_isometry(tip_target_pose, base_to_tip_target)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "Invalid target pose quaternion/position for tip '%s' (non-finite or zero-norm quaternion)",
            tip_link_.c_str());
        return false;
    }

    if (ik_tip_link_ == tip_link_) {
        ik_tip_target_pose = isometry_to_pose(base_to_tip_target);
        return true;
    }

    const Eigen::Isometry3d base_to_ik_tip_target =
        base_to_tip_target * ik_tip_to_tip_link_.inverse();
    if (!base_to_ik_tip_target.matrix().allFinite()) {
        return false;
    }

    ik_tip_target_pose = isometry_to_pose(base_to_ik_tip_target);
    return true;
}

void RmCustomIkController::schedule_moveit_retry(const rclcpp::Time & now_time)
{
    ++moveit_init_failure_count_;
    const double exp_delay = moveit_init_retry_initial_ *
        std::pow(2.0, static_cast<double>(std::max(0, moveit_init_failure_count_ - 1)));
    const double delay_sec = std::min(moveit_init_retry_max_, exp_delay);
    next_moveit_init_time_ = now_time + rclcpp::Duration::from_seconds(delay_sec);

    RCLCPP_WARN(
        get_logger(),
        "MoveIt init failed, retry #%d in %.2f s",
        moveit_init_failure_count_,
        delay_sec);
}

void RmCustomIkController::reset_moveit_retry(const rclcpp::Time & now_time)
{
    moveit_init_failure_count_ = 0;
    next_moveit_init_time_ = now_time;
}

void RmCustomIkController::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    if (!msg) {
        return;
    }

    if (msg->name.size() != msg->position.size()) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "JointState size mismatch: name=%zu, position=%zu",
            msg->name.size(),
            msg->position.size());
    }

    const size_t sz = std::min(msg->name.size(), msg->position.size());

    std::lock_guard<std::mutex> lock(joint_state_mutex_);
    for (size_t i = 0; i < sz; ++i) {
        latest_joint_positions_[msg->name[i]] = msg->position[i];
    }
    has_joint_state_ = true;
}

bool RmCustomIkController::lookup_target_pose(geometry_msgs::msg::Pose & target_pose, rclcpp::Time & stamp)
{
    try {
        const auto timeout = rclcpp::Duration::from_seconds(tf_lookup_timeout_);
        const auto latest_time = rclcpp::Time(0, 0, get_clock()->get_clock_type());
        const auto tf = tf_buffer_->lookupTransform(base_frame_, target_frame_, latest_time, timeout);

        target_pose.position.x = tf.transform.translation.x;
        target_pose.position.y = tf.transform.translation.y;
        target_pose.position.z = tf.transform.translation.z;
        target_pose.orientation = tf.transform.rotation;

        stamp = tf.header.stamp;
        return true;
    } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "TF lookup failed (%s -> %s): %s",
            base_frame_.c_str(),
            target_frame_.c_str(),
            e.what());
        return false;
    }
}

bool RmCustomIkController::has_complete_joint_seed(std::vector<std::string> & missing_joint_names) const
{
    missing_joint_names.clear();

    std::lock_guard<std::mutex> lock(joint_state_mutex_);
    if (!has_joint_state_) {
        return false;
    }

    for (const auto & joint_name : joint_names_) {
        if (latest_joint_positions_.find(joint_name) == latest_joint_positions_.end()) {
            missing_joint_names.push_back(joint_name);
        }
    }

    return missing_joint_names.empty();
}

bool RmCustomIkController::get_jump_reference_positions(std::vector<double> & reference_positions) const
{
    reference_positions.clear();

    if (has_last_published_ && last_published_positions_.size() == joint_names_.size()) {
        reference_positions = last_published_positions_;
        return true;
    }

    std::lock_guard<std::mutex> lock(joint_state_mutex_);
    if (!has_joint_state_) {
        return false;
    }

    reference_positions.reserve(joint_names_.size());
    for (const auto & joint_name : joint_names_) {
        const auto it = latest_joint_positions_.find(joint_name);
        if (it == latest_joint_positions_.end()) {
            reference_positions.clear();
            return false;
        }
        reference_positions.push_back(it->second);
    }

    return reference_positions.size() == joint_names_.size();
}

void RmCustomIkController::apply_jump_protection(std::vector<double> & target_joints)
{
    if (!enable_jump_protection_.load() || jump_protection_max_delta_ <= 0.0) {
        return;
    }

    std::vector<double> reference_positions;
    if (!get_jump_reference_positions(reference_positions)) {
        return;
    }
    if (reference_positions.size() != target_joints.size()) {
        return;
    }

    bool clamped = false;
    double max_raw_delta = 0.0;
    for (size_t i = 0; i < target_joints.size(); ++i) {
        const double raw_delta = target_joints[i] - reference_positions[i];
        max_raw_delta = std::max(max_raw_delta, std::abs(raw_delta));
        if (std::abs(raw_delta) > jump_protection_max_delta_) {
            target_joints[i] =
                reference_positions[i] + std::copysign(jump_protection_max_delta_, raw_delta);
            clamped = true;
        }
    }

    if (clamped) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "Jump protection clamped command (max_raw_delta=%.6f, max_allowed_delta=%.6f)",
            max_raw_delta,
            jump_protection_max_delta_);
    }
}

bool RmCustomIkController::is_target_redundant(
    const geometry_msgs::msg::Pose & target_pose,
    const rclcpp::Time & target_stamp) const
{
    double position_delta = 0.0;
    double orientation_delta = 0.0;
    bool same_stamp = false;

    const TargetDedupState dedup_state{
        last_target_pose_,
        has_last_target_pose_,
        last_target_stamp_,
        has_last_target_stamp_};

    const bool redundant = should_skip_target(
        target_pose,
        target_stamp,
        dedup_state,
        target_pose_position_threshold_,
        target_pose_orientation_threshold_,
        false,
        position_delta,
        orientation_delta,
        same_stamp);

    if (redundant) {
        RCLCPP_DEBUG_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "Skip IK/publish: redundant target (pos_delta=%.6f, ori_delta=%.6f, same_stamp=%s)",
            position_delta,
            orientation_delta,
            same_stamp ? "true" : "false");
    }

    return redundant;
}

bool RmCustomIkController::solve_ik(
    const geometry_msgs::msg::Pose & target_pose,
    std::vector<double> & joint_positions)
{
    if (!moveit_initialized_ || !joint_model_group_ || !robot_model_) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "MoveIt not initialized yet, cannot solve IK");
        return false;
    }

    std::vector<std::string> missing_joint_names;
    if (!has_complete_joint_seed(missing_joint_names)) {
        if (missing_joint_names.empty()) {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "No complete joint state seed available yet.");
        } else {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "Joint seed incomplete, missing joints: %s",
                join_strings(missing_joint_names).c_str());
        }
        return false;
    }

    moveit::core::RobotState state(robot_model_);
    state.setToDefaultValues();

    {
        std::lock_guard<std::mutex> lock(joint_state_mutex_);
        for (const auto & joint_name : joint_names_) {
            const auto it = latest_joint_positions_.find(joint_name);
            if (it != latest_joint_positions_.end()) {
                state.setVariablePosition(joint_name, it->second);
            }
        }
    }

    state.update();

    geometry_msgs::msg::Pose ik_tip_target_pose;
    if (!build_ik_target_pose(target_pose, ik_tip_target_pose)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "Failed to build IK target pose for tip '%s' -> ik_tip '%s'",
            tip_link_.c_str(),
            ik_tip_link_.c_str());
        return false;
    }

    bool ik_ok = false;
    for (int attempt = 0; attempt < ik_attempts_; ++attempt) {
        ik_ok = state.setFromIK(joint_model_group_, ik_tip_target_pose, ik_tip_link_, ik_timeout_);
        if (ik_ok) {
            break;
        }
        if (enable_random_ik_seed_retry_ && (attempt + 1) < ik_attempts_) {
            state.setToRandomPositions(joint_model_group_);
            state.update();
        }
    }

    if (!ik_ok) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "IK failed for frame '%s' in group '%s' (tip='%s', ik_tip='%s')",
            target_frame_.c_str(),
            move_group_name_.c_str(),
            tip_link_.c_str(),
            ik_tip_link_.c_str());
        return false;
    }

    state.copyJointGroupPositions(joint_model_group_, joint_positions);
    return true;
}

bool RmCustomIkController::validate_joint_positions(const std::vector<double> & joint_positions) const
{
    if (joint_positions.size() != joint_names_.size()) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "Invalid IK result size: got %zu, expected %zu",
            joint_positions.size(),
            joint_names_.size());
        return false;
    }

    for (size_t i = 0; i < joint_positions.size(); ++i) {
        if (!std::isfinite(joint_positions[i])) {
            RCLCPP_WARN(
                get_logger(),
                "Invalid IK joint value at index %zu (%s): %.6f",
                i,
                joint_names_[i].c_str(),
                joint_positions[i]);
            return false;
        }
    }

    return true;
}

bool RmCustomIkController::should_publish(const std::vector<double> & joint_positions)
{
    if (!has_last_published_) {
        return true;
    }

    if (joint_positions.size() != last_published_positions_.size()) {
        return true;
    }

    double max_delta = 0.0;
    for (size_t i = 0; i < joint_positions.size(); ++i) {
        max_delta = std::max(max_delta, std::abs(joint_positions[i] - last_published_positions_[i]));
    }

    if (max_delta <= joint_delta_threshold_) {
        RCLCPP_DEBUG_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "Skip publish: max joint delta %.6f <= threshold %.6f",
            max_delta,
            joint_delta_threshold_);
        return false;
    }

    return true;
}

trajectory_msgs::msg::JointTrajectory RmCustomIkController::build_trajectory(
    const std::vector<double> & joint_positions) const
{
    return build_single_point_trajectory(joint_positions);
}

trajectory_msgs::msg::JointTrajectory RmCustomIkController::build_single_point_trajectory(
    const std::vector<double> & joint_positions) const
{
    trajectory_msgs::msg::JointTrajectory msg;
    msg.header.stamp = now();
    msg.joint_names = joint_names_;

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = joint_positions;
    point.velocities.assign(joint_positions.size(), 0.0);
    point.time_from_start = rclcpp::Duration::from_seconds(trajectory_duration_);

    msg.points.push_back(point);
    return msg;
}

void RmCustomIkController::timer_callback()
{
    if (!enable_publish_loop_.load()) {
        return;
    }

    const auto loop_start = std::chrono::steady_clock::now();
    const auto now_time = now();

    if (!moveit_initialized_) {
        if (now_time < next_moveit_init_time_) {
            const double wait_sec = std::max(
                0.0,
                (next_moveit_init_time_ - now_time).seconds());
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "MoveIt is not initialized yet. Waiting %.2f s before next init retry.",
                wait_sec);
            return;
        }
        if (!init_moveit()) {
            schedule_moveit_retry(now_time);
            return;
        }
        reset_moveit_retry(now_time);
    }

    const auto tf_begin = std::chrono::steady_clock::now();
    geometry_msgs::msg::Pose target_pose;
    rclcpp::Time target_stamp;
    if (!lookup_target_pose(target_pose, target_stamp)) {
        return;
    }
    const auto tf_end = std::chrono::steady_clock::now();

    bool redundant_target = false;
    if (!disable_redundant_target_check_) {
        redundant_target = is_target_redundant(target_pose, target_stamp);
    }

    if (redundant_target) {
        return;
    }

    const auto ik_begin = std::chrono::steady_clock::now();
    std::vector<double> target_joints;
    if (!solve_ik(target_pose, target_joints)) {
        return;
    }
    const auto ik_end = std::chrono::steady_clock::now();

    if (!validate_joint_positions(target_joints)) {
        return;
    }

    TargetDedupState dedup_state{
        last_target_pose_,
        has_last_target_pose_,
        last_target_stamp_,
        has_last_target_stamp_};
    on_valid_ik(target_stamp, dedup_state);
    last_target_stamp_ = dedup_state.last_stamp;
    has_last_target_stamp_ = dedup_state.has_last_stamp;

    apply_jump_protection(target_joints);

    if (!should_publish(target_joints)) {
        return;
    }

    auto traj_msg = build_trajectory(target_joints);
    if (traj_msg.points.empty()) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "Built trajectory is empty, skip publish.");
        return;
    }

    trajectory_pub_->publish(traj_msg);

    last_published_positions_ = target_joints;
    has_last_published_ = true;

    on_publish(target_pose, dedup_state);
    last_target_pose_ = dedup_state.last_pose;
    has_last_target_pose_ = dedup_state.has_last_pose;

    const auto loop_end = std::chrono::steady_clock::now();

    const double tf_ms = std::chrono::duration<double, std::milli>(tf_end - tf_begin).count();
    const double ik_ms = std::chrono::duration<double, std::milli>(ik_end - ik_begin).count();
    const double loop_ms = std::chrono::duration<double, std::milli>(loop_end - loop_start).count();

    RCLCPP_DEBUG_THROTTLE(
        get_logger(),
        *get_clock(),
        1000,
        "Loop timing: tf=%.3f ms, ik=%.3f ms, total=%.3f ms",
        tf_ms,
        ik_ms,
        loop_ms);

    if (loop_ms > publish_period_ * 1000.0) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "Loop overload: total=%.3f ms > period=%.3f ms",
            loop_ms,
            publish_period_ * 1000.0);
    }
}

}  // namespace rm_custom_ik_controller

RCLCPP_COMPONENTS_REGISTER_NODE(rm_custom_ik_controller::RmCustomIkController)
