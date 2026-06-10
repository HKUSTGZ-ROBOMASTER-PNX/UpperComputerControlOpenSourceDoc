#ifndef RM_CUSTOM_IK_CONTROLLER__TARGET_DEDUP_STATE_HPP_
#define RM_CUSTOM_IK_CONTROLLER__TARGET_DEDUP_STATE_HPP_

#pragma once

#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/time.hpp"

#include "rm_custom_ik_controller/pose_compare.hpp"

namespace rm_custom_ik_controller
{

struct TargetDedupState
{
    geometry_msgs::msg::Pose last_pose{};
    bool has_last_pose{false};
    rclcpp::Time last_stamp{0, 0, RCL_ROS_TIME};
    bool has_last_stamp{false};
};

inline bool should_skip_target(
    const geometry_msgs::msg::Pose & target_pose,
    const rclcpp::Time & target_stamp,
    const TargetDedupState & state,
    double position_threshold,
    double orientation_threshold,
    bool enable_stamp_check,
    double & position_delta,
    double & orientation_delta,
    bool & same_stamp)
{
    const TargetCompareConfig config{
        position_threshold,
        orientation_threshold,
        enable_stamp_check};

    return is_target_redundant(
        target_pose,
        target_stamp,
        state.last_pose,
        state.has_last_pose,
        state.last_stamp,
        state.has_last_stamp,
        config,
        position_delta,
        orientation_delta,
        same_stamp);
}

inline void on_valid_ik(const rclcpp::Time & target_stamp, TargetDedupState & state)
{
    state.last_stamp = target_stamp;
    state.has_last_stamp = true;
}

inline void on_publish(const geometry_msgs::msg::Pose & target_pose, TargetDedupState & state)
{
    state.last_pose = target_pose;
    state.has_last_pose = true;
}

}  // namespace rm_custom_ik_controller

#endif  // RM_CUSTOM_IK_CONTROLLER__TARGET_DEDUP_STATE_HPP_
