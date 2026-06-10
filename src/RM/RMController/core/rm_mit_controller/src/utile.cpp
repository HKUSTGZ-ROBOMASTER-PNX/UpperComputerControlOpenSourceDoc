#include "rm_mit_controller/utile.hpp"
#include <algorithm>
#include <cmath>

#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/model.hpp>

namespace RM_hardware_interface{

std::string build_joint_param_topic(
    const std::string & param_topic_prefix,
    const std::string & joint_name,
    const std::string & param_name)
{
    std::string prefix = param_topic_prefix;
    while(!prefix.empty() && prefix.back() == '/'){
        prefix.pop_back();
    }
    return prefix + "/" + joint_name + "/" + param_name;
}

JointStateRefDebugPublisher::JointStateRefDebugPublisher() = default;

JointStateRefDebugPublisher::JointStateRefDebugPublisher(
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
    const std::string & joint_name)
{
    const std::string topic_prefix = std::string(node->get_name()) + "/" + joint_name;
    state_vel_raw_publisher = node->create_publisher<std_msgs::msg::Float32>(topic_prefix + "/state/velocity", 1);
    state_effort_raw_publisher = node->create_publisher<std_msgs::msg::Float32>(topic_prefix + "/state/effort", 1);
    state_position_raw_publisher = node->create_publisher<std_msgs::msg::Float32>(topic_prefix + "/state/position", 1);
    ref_position_raw_publisher = node->create_publisher<std_msgs::msg::Float32>(topic_prefix + "/ref/position", 1);
    ref_velocity_raw_publisher = node->create_publisher<std_msgs::msg::Float32>(topic_prefix + "/ref/velocity", 1);
    ref_effort_raw_publisher = node->create_publisher<std_msgs::msg::Float32>(topic_prefix + "/ref/effort", 1);
}

JointStateRefDebugPublisher::JointStateRefDebugPublisher(JointStateRefDebugPublisher && other) noexcept
: state_vel_raw_publisher(std::move(other.state_vel_raw_publisher)),
  state_effort_raw_publisher(std::move(other.state_effort_raw_publisher)),
  state_position_raw_publisher(std::move(other.state_position_raw_publisher)),
  ref_position_raw_publisher(std::move(other.ref_position_raw_publisher)),
  ref_velocity_raw_publisher(std::move(other.ref_velocity_raw_publisher)),
  ref_effort_raw_publisher(std::move(other.ref_effort_raw_publisher)),
  state_vel_publisher(std::move(other.state_vel_publisher)),
  state_effort_publisher(std::move(other.state_effort_publisher)),
  state_position_publisher(std::move(other.state_position_publisher)),
  ref_position_publisher(std::move(other.ref_position_publisher)),
  ref_velocity_publisher(std::move(other.ref_velocity_publisher)),
  ref_effort_publisher(std::move(other.ref_effort_publisher)),
  has_active_subscriber_cache_(other.has_active_subscriber_cache_.load(std::memory_order_relaxed)),
  realtime_publishers_ready_(other.realtime_publishers_ready_.load(std::memory_order_relaxed))
{}

JointStateRefDebugPublisher & JointStateRefDebugPublisher::operator=(JointStateRefDebugPublisher && other) noexcept{
    if(this == &other){
        return *this;
    }

    state_vel_raw_publisher = std::move(other.state_vel_raw_publisher);
    state_effort_raw_publisher = std::move(other.state_effort_raw_publisher);
    state_position_raw_publisher = std::move(other.state_position_raw_publisher);
    ref_position_raw_publisher = std::move(other.ref_position_raw_publisher);
    ref_velocity_raw_publisher = std::move(other.ref_velocity_raw_publisher);
    ref_effort_raw_publisher = std::move(other.ref_effort_raw_publisher);
    state_vel_publisher = std::move(other.state_vel_publisher);
    state_effort_publisher = std::move(other.state_effort_publisher);
    state_position_publisher = std::move(other.state_position_publisher);
    ref_position_publisher = std::move(other.ref_position_publisher);
    ref_velocity_publisher = std::move(other.ref_velocity_publisher);
    ref_effort_publisher = std::move(other.ref_effort_publisher);
    has_active_subscriber_cache_.store(
        other.has_active_subscriber_cache_.load(std::memory_order_relaxed),
        std::memory_order_relaxed);
    realtime_publishers_ready_.store(
        other.realtime_publishers_ready_.load(std::memory_order_relaxed),
        std::memory_order_relaxed);
    return *this;
}

void JointStateRefDebugPublisher::publish(
    double state_position,
    double state_velocity,
    double state_effort,
    double ref_position,
    double ref_velocity,
    double ref_effort)
{
    if(!has_active_subscriber_cache_.load(std::memory_order_relaxed) ||
       !realtime_publishers_ready_.load(std::memory_order_acquire)){
        return;
    }

    std_msgs::msg::Float32 msg;
    msg.data = state_position;
    state_position_publisher->try_publish(msg);
    msg.data = state_velocity;
    state_vel_publisher->try_publish(msg);
    msg.data = state_effort;
    state_effort_publisher->try_publish(msg);
    msg.data = ref_position;
    ref_position_publisher->try_publish(msg);
    msg.data = ref_velocity;
    ref_velocity_publisher->try_publish(msg);
    msg.data = ref_effort;
    ref_effort_publisher->try_publish(msg);
}

void JointStateRefDebugPublisher::refresh_subscription_cache(){
    const bool has_subscriber =
        has_subscribers(state_vel_raw_publisher) ||
        has_subscribers(state_effort_raw_publisher) ||
        has_subscribers(state_position_raw_publisher) ||
        has_subscribers(ref_position_raw_publisher) ||
        has_subscribers(ref_velocity_raw_publisher) ||
        has_subscribers(ref_effort_raw_publisher);

    if(has_subscriber && !realtime_publishers_ready_.load(std::memory_order_relaxed)){
        state_vel_publisher = std::make_shared<RealtimeFloatPublisher>(state_vel_raw_publisher);
        state_effort_publisher = std::make_shared<RealtimeFloatPublisher>(state_effort_raw_publisher);
        state_position_publisher = std::make_shared<RealtimeFloatPublisher>(state_position_raw_publisher);
        ref_position_publisher = std::make_shared<RealtimeFloatPublisher>(ref_position_raw_publisher);
        ref_velocity_publisher = std::make_shared<RealtimeFloatPublisher>(ref_velocity_raw_publisher);
        ref_effort_publisher = std::make_shared<RealtimeFloatPublisher>(ref_effort_raw_publisher);
        realtime_publishers_ready_.store(true, std::memory_order_release);
    }

    has_active_subscriber_cache_.store(has_subscriber, std::memory_order_relaxed);
}

bool JointStateRefDebugPublisher::has_active_subscriber() const noexcept{
    return has_active_subscriber_cache_.load(std::memory_order_relaxed);
}

bool JointStateRefDebugPublisher::has_subscribers(const FloatPublisherPtr & publisher){
    return publisher &&
           (publisher->get_subscription_count() + publisher->get_intra_process_subscription_count()) > 0U;
}

ChangeAbleParam::ChangeAbleParam(
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
    const std::string & topic_name,
    double default_value)
{
    value_.store(default_value, std::memory_order_relaxed);
    subscription_ = node->create_subscription<std_msgs::msg::Float32>(
        topic_name,
        rclcpp::SystemDefaultsQoS(),
        [this](const std_msgs::msg::Float32::SharedPtr msg){
            value_.store(msg->data, std::memory_order_relaxed);
        });
}

double ChangeAbleParam::get_value() const noexcept{
    return value_.load(std::memory_order_relaxed);
}

JointControlParam::JointControlParam(
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
    const std::string & param_topic_prefix,
    const std::string & joint_name,
    double init_kp,
    double init_kd,
    double init_dead_band,
    double init_max_output)
: kp_(node, build_joint_param_topic(param_topic_prefix, joint_name, "kp"), init_kp),
  kd_(node, build_joint_param_topic(param_topic_prefix, joint_name, "kd"), init_kd),
  dead_band_(node, build_joint_param_topic(param_topic_prefix, joint_name, "dead_band"), init_dead_band),
  max_output_(node, build_joint_param_topic(param_topic_prefix, joint_name, "max_output"), init_max_output)
{}

double JointControlParam::compute(
    double target_position,
    double target_velocity,
    double position,
    double velocity,
    double c_ff,
    bool correct_velocity) const
{
    double corrected_target_velocity = target_velocity;
    if(correct_velocity && (target_position - position) * target_velocity < 0.0){
        corrected_target_velocity = -target_velocity;
    }

    double position_error = target_position - position;
    double velocity_error = corrected_target_velocity - velocity;
    if(std::abs(position_error) < std::abs(dead_band_.get_value())){
        position_error = 0.0;
        velocity_error = 0.0;
    }

    const double output = get_kp() * position_error + get_kd() * velocity_error + c_ff;
    const double limit = get_max_output();
    return std::clamp(output, -limit, limit);
}

void JointControlParam::clear_integral() noexcept {}

double JointControlParam::get_kp() const noexcept{
    return kp_.get_value();
}

double JointControlParam::get_kd() const noexcept{
    return kd_.get_value();
}

double JointControlParam::get_dead_band() const noexcept{
    return dead_band_.get_value();
}

double JointControlParam::get_max_output() const noexcept{
    return std::abs(max_output_.get_value());
}

std::unique_ptr<pinocchio::Model> get_sub_arm(
    std::string start_joint, 
    std::string end_joint,
    const pinocchio::Model & full_model){

    const static auto logger = rclcpp::get_logger("RMMitController.utile.get_sub_arm");

    if(!full_model.existJointName(start_joint) || !full_model.existJointName(end_joint)){
        RCLCPP_ERROR(logger,"start_joint or end_joint not exist in full_model");
        return nullptr;
    }

    auto end_joint_id = full_model.getJointId(end_joint);
    auto start_joint_id = full_model.getJointId(start_joint);

    Eigen::VectorXd q0 = pinocchio::neutral(full_model);

    std::vector<pinocchio::JointIndex> joint_chain;
    pinocchio::JointIndex current_joint_id = end_joint_id;
    while(current_joint_id > 0){
        joint_chain.push_back(current_joint_id);
        RCLCPP_INFO(logger,"joint in chain: %s",full_model.names[current_joint_id].c_str());
        if(current_joint_id == start_joint_id){
            break;
        }
        current_joint_id = full_model.parents[current_joint_id];
    }
    if(joint_chain.back() != start_joint_id){
        RCLCPP_ERROR(logger,"end_joint is not the child of start_joint");
        return nullptr;
    }
    std::reverse(joint_chain.begin(),joint_chain.end());
    RCLCPP_INFO(logger,"extract target arm, joint chain size: %zu",joint_chain.size());

    std::vector<pinocchio::JointIndex> joints_to_reduce_ids;

    for(int i=1;i<full_model.njoints;++i){
        if(std::find(joint_chain.begin(),joint_chain.end(),i) == joint_chain.end()){
            joints_to_reduce_ids.push_back(i);
        }
    }
    RCLCPP_INFO(logger,"joints to reduce size: %zu",joints_to_reduce_ids.size());

    auto sub_model = std::make_unique<pinocchio::Model>(pinocchio::buildReducedModel(full_model, joints_to_reduce_ids, q0));
    RCLCPP_INFO(logger,"get sub arm model with %u joints ok !",sub_model->njoints);
    return sub_model;
}


} // namespace RM_hardware_interface
