#include "gtest/gtest.h"

#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"

#include "rm_custom_ik_controller/pose_compare.hpp"

namespace
{

geometry_msgs::msg::Pose make_pose(
    double x,
    double y,
    double z,
    double qx,
    double qy,
    double qz,
    double qw)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation.x = qx;
    pose.orientation.y = qy;
    pose.orientation.z = qz;
    pose.orientation.w = qw;
    return pose;
}

}  // namespace

TEST(PoseCompareTest, same_pose_is_redundant_even_if_stamp_changes)
{
    const auto pose = make_pose(0.1, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0);

    const rclcpp::Time last_stamp(10, 0, RCL_ROS_TIME);
    const rclcpp::Time new_stamp(11, 0, RCL_ROS_TIME);

    rm_custom_ik_controller::TargetCompareConfig config;
    config.position_threshold = 1e-4;
    config.orientation_threshold = 1e-4;
    config.enable_stamp_check = true;

    double position_delta = 0.0;
    double orientation_delta = 0.0;
    bool same_stamp = false;

    const bool redundant = rm_custom_ik_controller::is_target_redundant(
        pose,
        new_stamp,
        pose,
        true,
        last_stamp,
        true,
        config,
        position_delta,
        orientation_delta,
        same_stamp);

    EXPECT_TRUE(redundant);
    EXPECT_FALSE(same_stamp);
    EXPECT_NEAR(position_delta, 0.0, 1e-12);
    EXPECT_NEAR(orientation_delta, 0.0, 1e-12);
}

TEST(PoseCompareTest, moved_pose_is_not_redundant)
{
    const auto pose_old = make_pose(0.1, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0);
    const auto pose_new = make_pose(0.2, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0);

    rm_custom_ik_controller::TargetCompareConfig config;
    config.position_threshold = 1e-3;
    config.orientation_threshold = 1e-3;
    config.enable_stamp_check = false;

    double position_delta = 0.0;
    double orientation_delta = 0.0;
    bool same_stamp = false;

    const bool redundant = rm_custom_ik_controller::is_target_redundant(
        pose_new,
        rclcpp::Time(0, 0, RCL_ROS_TIME),
        pose_old,
        true,
        rclcpp::Time(0, 0, RCL_ROS_TIME),
        true,
        config,
        position_delta,
        orientation_delta,
        same_stamp);

    EXPECT_FALSE(redundant);
    EXPECT_GT(position_delta, config.position_threshold);
    EXPECT_FALSE(same_stamp);
}

TEST(PoseCompareTest, same_stamp_with_pose_change_is_not_redundant)
{
    const auto pose_old = make_pose(0.1, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0);
    const auto pose_new = make_pose(0.5, 0.2, 0.1, 0.0, 0.0, 0.0, 1.0);

    const rclcpp::Time stamp(42, 0, RCL_ROS_TIME);

    rm_custom_ik_controller::TargetCompareConfig config;
    config.position_threshold = 1e-6;
    config.orientation_threshold = 1e-6;
    config.enable_stamp_check = true;

    double position_delta = 0.0;
    double orientation_delta = 0.0;
    bool same_stamp = false;

    const bool redundant = rm_custom_ik_controller::is_target_redundant(
        pose_new,
        stamp,
        pose_old,
        true,
        stamp,
        true,
        config,
        position_delta,
        orientation_delta,
        same_stamp);

    EXPECT_FALSE(redundant);
    EXPECT_TRUE(same_stamp);
}

TEST(PoseCompareTest, same_stamp_can_trigger_fallback_without_last_pose)
{
    const auto pose_old = make_pose(0.1, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0);
    const auto pose_new = make_pose(0.5, 0.2, 0.1, 0.0, 0.0, 0.0, 1.0);

    const rclcpp::Time stamp(42, 0, RCL_ROS_TIME);

    rm_custom_ik_controller::TargetCompareConfig config;
    config.position_threshold = 1e-6;
    config.orientation_threshold = 1e-6;
    config.enable_stamp_check = true;

    double position_delta = 0.0;
    double orientation_delta = 0.0;
    bool same_stamp = false;

    const bool redundant = rm_custom_ik_controller::is_target_redundant(
        pose_new,
        stamp,
        pose_old,
        false,
        stamp,
        true,
        config,
        position_delta,
        orientation_delta,
        same_stamp);

    EXPECT_TRUE(redundant);
    EXPECT_TRUE(same_stamp);
}
