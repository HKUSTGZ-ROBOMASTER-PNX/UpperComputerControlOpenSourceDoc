#include "gtest/gtest.h"

#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"

#include "rm_custom_ik_controller/target_dedup_state.hpp"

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

TEST(TargetDedupStateTest, failed_ik_path_does_not_block_retry_on_same_stamp)
{
    rm_custom_ik_controller::TargetDedupState state;
    const auto pose = make_pose(0.1, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0);
    const rclcpp::Time stamp(100, 0, RCL_ROS_TIME);

    double position_delta = 0.0;
    double orientation_delta = 0.0;
    bool same_stamp = false;

    const bool first_skip = rm_custom_ik_controller::should_skip_target(
        pose,
        stamp,
        state,
        1e-4,
        1e-4,
        false,
        position_delta,
        orientation_delta,
        same_stamp);
    EXPECT_FALSE(first_skip);

    // Simulate IK failure: do not call on_valid_ik or on_publish.
    const bool second_skip = rm_custom_ik_controller::should_skip_target(
        pose,
        stamp,
        state,
        1e-4,
        1e-4,
        false,
        position_delta,
        orientation_delta,
        same_stamp);
    EXPECT_FALSE(second_skip);
}

TEST(TargetDedupStateTest, publish_transition_sets_pose_baseline_for_dedup)
{
    rm_custom_ik_controller::TargetDedupState state;
    const auto pose = make_pose(0.1, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0);
    const rclcpp::Time stamp(200, 0, RCL_ROS_TIME);

    double position_delta = 0.0;
    double orientation_delta = 0.0;
    bool same_stamp = false;

    EXPECT_FALSE(
        rm_custom_ik_controller::should_skip_target(
            pose,
            stamp,
            state,
            1e-4,
            1e-4,
            false,
            position_delta,
            orientation_delta,
            same_stamp));

    rm_custom_ik_controller::on_valid_ik(stamp, state);

    // No pose baseline yet, should still not dedup.
    EXPECT_FALSE(
        rm_custom_ik_controller::should_skip_target(
            pose,
            stamp,
            state,
            1e-4,
            1e-4,
            false,
            position_delta,
            orientation_delta,
            same_stamp));

    rm_custom_ik_controller::on_publish(pose, state);

    // Once publish updates pose baseline, identical target becomes redundant.
    EXPECT_TRUE(
        rm_custom_ik_controller::should_skip_target(
            pose,
            stamp,
            state,
            1e-4,
            1e-4,
            false,
            position_delta,
            orientation_delta,
            same_stamp));
}

TEST(TargetDedupStateTest, stamp_fallback_only_applies_when_enabled_without_pose_baseline)
{
    rm_custom_ik_controller::TargetDedupState state;
    const auto pose = make_pose(0.1, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0);
    const rclcpp::Time stamp(300, 0, RCL_ROS_TIME);

    double position_delta = 0.0;
    double orientation_delta = 0.0;
    bool same_stamp = false;

    rm_custom_ik_controller::on_valid_ik(stamp, state);
    EXPECT_TRUE(state.has_last_stamp);
    EXPECT_FALSE(state.has_last_pose);

    EXPECT_FALSE(
        rm_custom_ik_controller::should_skip_target(
            pose,
            stamp,
            state,
            1e-4,
            1e-4,
            false,
            position_delta,
            orientation_delta,
            same_stamp));

    EXPECT_TRUE(
        rm_custom_ik_controller::should_skip_target(
            pose,
            stamp,
            state,
            1e-4,
            1e-4,
            true,
            position_delta,
            orientation_delta,
            same_stamp));
}
