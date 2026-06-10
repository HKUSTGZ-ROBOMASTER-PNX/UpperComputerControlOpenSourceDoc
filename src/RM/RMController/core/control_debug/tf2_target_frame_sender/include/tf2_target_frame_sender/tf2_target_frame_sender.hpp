#ifndef TF2_TARGET_FRAME_SENDER__TF2_TARGET_FRAME_SENDER_HPP_
#define TF2_TARGET_FRAME_SENDER__TF2_TARGET_FRAME_SENDER_HPP_

#include <mutex>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace tf2_target_frame_sender
{

class Tf2TargetFrameSender : public rclcpp::Node
{
public:
    Tf2TargetFrameSender();

private:
    void init_parameters();
    void setup_ros_interfaces();

    void publish_transform();
    void target_euler_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);

    bool is_euler_target_valid(const geometry_msgs::msg::TwistStamped & msg) const;

    std::string base_frame_;
    std::string target_frame_;
    std::string target_euler_topic_;
    std::string publish_pose_topic_;

    double publish_rate_{50.0};
    bool accept_pose_header_frame_id_{false};
    bool log_pose_update_{true};

    geometry_msgs::msg::TransformStamped current_transform_;
    std::mutex transform_mutex_;

    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr target_euler_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace tf2_target_frame_sender

#endif  // TF2_TARGET_FRAME_SENDER__TF2_TARGET_FRAME_SENDER_HPP_
