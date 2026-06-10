#include "tf2_target_frame_sender/tf2_target_frame_sender.hpp"

#include <cmath>

#include "tf2/LinearMath/Quaternion.h"

namespace tf2_target_frame_sender
{

Tf2TargetFrameSender::Tf2TargetFrameSender()
: Node("tf2_target_frame_sender")
{
    init_parameters();
    setup_ros_interfaces();

    RCLCPP_INFO(
        get_logger(),
        "Tf2TargetFrameSender started. publishing: %s -> %s, topic: %s, rate: %.2f Hz",
        base_frame_.c_str(),
        target_frame_.c_str(),
        target_euler_topic_.c_str(),
        publish_rate_);
}

void Tf2TargetFrameSender::init_parameters()
{
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("target_frame", "right_ee_target");
    declare_parameter<std::string>("target_euler_topic", "~/set_target_euler");

    declare_parameter<double>("publish_rate", 50.0);
    declare_parameter<bool>("accept_pose_header_frame_id", false);
    declare_parameter<bool>("log_pose_update", true);
    declare_parameter<std::string>("publish_pose_topic", "~/current_pose");

    declare_parameter<double>("init_x", 0.35);
    declare_parameter<double>("init_y", -0.20);
    declare_parameter<double>("init_z", 0.35);
    declare_parameter<double>("init_roll", 0.0);
    declare_parameter<double>("init_pitch", 0.0);
    declare_parameter<double>("init_yaw", 0.0);

    get_parameter("base_frame", base_frame_);
    get_parameter("target_frame", target_frame_);
    get_parameter("target_euler_topic", target_euler_topic_);
    get_parameter("publish_rate", publish_rate_);
    get_parameter("accept_pose_header_frame_id", accept_pose_header_frame_id_);
    get_parameter("log_pose_update", log_pose_update_);
    get_parameter("publish_pose_topic", publish_pose_topic_);

    double init_x = 0.0;
    double init_y = 0.0;
    double init_z = 0.0;
    double init_roll = 0.0;
    double init_pitch = 0.0;
    double init_yaw = 0.0;

    get_parameter("init_x", init_x);
    get_parameter("init_y", init_y);
    get_parameter("init_z", init_z);
    get_parameter("init_roll", init_roll);
    get_parameter("init_pitch", init_pitch);
    get_parameter("init_yaw", init_yaw);

    if (base_frame_.empty()) {
        throw std::runtime_error("Parameter 'base_frame' must not be empty");
    }
    if (target_frame_.empty()) {
        throw std::runtime_error("Parameter 'target_frame' must not be empty");
    }
    if (target_euler_topic_.empty()) {
        throw std::runtime_error("Parameter 'target_euler_topic' must not be empty");
    }
    if (publish_rate_ <= 0.0) {
        throw std::runtime_error("Parameter 'publish_rate' must be > 0");
    }

    tf2::Quaternion q;
    q.setRPY(init_roll, init_pitch, init_yaw);
    q.normalize();

    current_transform_.header.frame_id = base_frame_;
    current_transform_.child_frame_id = target_frame_;
    current_transform_.transform.translation.x = init_x;
    current_transform_.transform.translation.y = init_y;
    current_transform_.transform.translation.z = init_z;
    current_transform_.transform.rotation.x = q.x();
    current_transform_.transform.rotation.y = q.y();
    current_transform_.transform.rotation.z = q.z();
    current_transform_.transform.rotation.w = q.w();
}

void Tf2TargetFrameSender::setup_ros_interfaces()
{
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

    target_euler_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        target_euler_topic_,
        rclcpp::QoS(10),
        std::bind(&Tf2TargetFrameSender::target_euler_callback, this, std::placeholders::_1));

    if (!publish_pose_topic_.empty()) {
        pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
            publish_pose_topic_, rclcpp::QoS(10));
        RCLCPP_INFO(
            get_logger(), "Pose publisher created on topic: %s", publish_pose_topic_.c_str());
    }

    auto period = std::chrono::duration<double>(1.0 / publish_rate_);
    publish_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&Tf2TargetFrameSender::publish_transform, this));
}

bool Tf2TargetFrameSender::is_euler_target_valid(const geometry_msgs::msg::TwistStamped & msg) const
{
    const auto & p = msg.twist.linear;
    const auto & rpy = msg.twist.angular;

    const bool position_valid = std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
    const bool rpy_valid =
        std::isfinite(rpy.x) && std::isfinite(rpy.y) && std::isfinite(rpy.z);

    return position_valid && rpy_valid;
}

void Tf2TargetFrameSender::target_euler_callback(
    const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
    if (!msg) {
        return;
    }

    if (!is_euler_target_valid(*msg)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "Ignore invalid euler target update: non-finite value.");
        return;
    }

    std::lock_guard<std::mutex> lock(transform_mutex_);

    if (!msg->header.frame_id.empty()) {
        if (accept_pose_header_frame_id_) {
            if (base_frame_ != msg->header.frame_id) {
                base_frame_ = msg->header.frame_id;
                current_transform_.header.frame_id = base_frame_;
                RCLCPP_INFO(
                    get_logger(),
                    "Base frame updated from euler target header: %s",
                    base_frame_.c_str());
            }
        } else if (msg->header.frame_id != base_frame_) {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "Euler target header frame_id='%s' ignored. Current base_frame='%s'.",
                msg->header.frame_id.c_str(),
                base_frame_.c_str());
        }
    }

    const double roll = msg->twist.angular.x;
    const double pitch = msg->twist.angular.y;
    const double yaw = msg->twist.angular.z;

    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();

    current_transform_.transform.translation.x = msg->twist.linear.x;
    current_transform_.transform.translation.y = msg->twist.linear.y;
    current_transform_.transform.translation.z = msg->twist.linear.z;
    current_transform_.transform.rotation.x = q.x();
    current_transform_.transform.rotation.y = q.y();
    current_transform_.transform.rotation.z = q.z();
    current_transform_.transform.rotation.w = q.w();

    if (log_pose_update_) {
        RCLCPP_INFO_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "Target updated: pos=[%.4f, %.4f, %.4f], rpy=[%.4f, %.4f, %.4f], q=[%.4f, %.4f, %.4f, %.4f]",
            current_transform_.transform.translation.x,
            current_transform_.transform.translation.y,
            current_transform_.transform.translation.z,
            roll,
            pitch,
            yaw,
            current_transform_.transform.rotation.x,
            current_transform_.transform.rotation.y,
            current_transform_.transform.rotation.z,
            current_transform_.transform.rotation.w);
    }
}

void Tf2TargetFrameSender::publish_transform()
{
    geometry_msgs::msg::TransformStamped transform;

    {
        std::lock_guard<std::mutex> lock(transform_mutex_);
        transform = current_transform_;
    }

    transform.header.stamp = now();
    tf_broadcaster_->sendTransform(transform);

    if (pose_pub_) {
        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.stamp = transform.header.stamp;
        pose_msg.header.frame_id = transform.header.frame_id;
        pose_msg.pose.position.x = transform.transform.translation.x;
        pose_msg.pose.position.y = transform.transform.translation.y;
        pose_msg.pose.position.z = transform.transform.translation.z;
        pose_msg.pose.orientation = transform.transform.rotation;
        pose_pub_->publish(pose_msg);
    }
}

}  // namespace tf2_target_frame_sender
