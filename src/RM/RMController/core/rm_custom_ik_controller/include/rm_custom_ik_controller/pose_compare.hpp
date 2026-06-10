#ifndef RM_CUSTOM_IK_CONTROLLER__POSE_COMPARE_HPP_
#define RM_CUSTOM_IK_CONTROLLER__POSE_COMPARE_HPP_

#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/time.hpp"

namespace rm_custom_ik_controller
{

struct TargetCompareConfig
{
    double position_threshold{1e-4};
    double orientation_threshold{1e-3};
    bool enable_stamp_check{true};
};

inline double quaternion_angular_distance(
    const geometry_msgs::msg::Quaternion & lhs,
    const geometry_msgs::msg::Quaternion & rhs)
{
    const double lhs_norm = std::sqrt(lhs.x * lhs.x + lhs.y * lhs.y + lhs.z * lhs.z + lhs.w * lhs.w);
    const double rhs_norm = std::sqrt(rhs.x * rhs.x + rhs.y * rhs.y + rhs.z * rhs.z + rhs.w * rhs.w);
    const double eps = std::numeric_limits<double>::epsilon();
    if (lhs_norm <= eps || rhs_norm <= eps) {
        return std::numeric_limits<double>::infinity();
    }

    double dot =
        (lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z + lhs.w * rhs.w) /
        (lhs_norm * rhs_norm);
    dot = std::clamp(std::abs(dot), 0.0, 1.0);
    return 2.0 * std::acos(dot);
}

inline double pose_position_distance(
    const geometry_msgs::msg::Pose & lhs,
    const geometry_msgs::msg::Pose & rhs)
{
    const double dx = lhs.position.x - rhs.position.x;
    const double dy = lhs.position.y - rhs.position.y;
    const double dz = lhs.position.z - rhs.position.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

inline bool is_target_redundant(
    const geometry_msgs::msg::Pose & target_pose,
    const rclcpp::Time & target_stamp,
    const geometry_msgs::msg::Pose & last_pose,
    bool has_last_pose,
    const rclcpp::Time & last_stamp,
    bool has_last_stamp,
    const TargetCompareConfig & config,
    double & position_delta,
    double & orientation_delta,
    bool & same_stamp)
{
    position_delta = std::numeric_limits<double>::infinity();
    orientation_delta = std::numeric_limits<double>::infinity();
    same_stamp = false;

    const bool can_compare_pose = has_last_pose;
    const bool can_compare_stamp =
        config.enable_stamp_check && has_last_stamp && target_stamp.nanoseconds() != 0;

    bool same_pose = false;
    if (can_compare_pose) {
        position_delta = pose_position_distance(target_pose, last_pose);
        orientation_delta = quaternion_angular_distance(target_pose.orientation, last_pose.orientation);
        same_pose =
            position_delta <= config.position_threshold &&
            orientation_delta <= config.orientation_threshold;
    }

    if (can_compare_stamp) {
        same_stamp = target_stamp == last_stamp;
    }

    const bool stamp_only_redundant = can_compare_stamp && !can_compare_pose && same_stamp;
    return same_pose || stamp_only_redundant;
}

}  // namespace rm_custom_ik_controller

#endif  // RM_CUSTOM_IK_CONTROLLER__POSE_COMPARE_HPP_
