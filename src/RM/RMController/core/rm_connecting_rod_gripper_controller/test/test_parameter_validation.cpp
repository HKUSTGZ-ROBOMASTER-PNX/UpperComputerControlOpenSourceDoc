#include "gtest/gtest.h"

#include "rm_connecting_rod_gripper_controller/gripper_core.hpp"

namespace core = RM_hardware_interface::rm_connecting_rod_gripper_controller;

namespace
{

::rm_connecting_rod_gripper_controller::Params make_valid_params()
{
    ::rm_connecting_rod_gripper_controller::Params params;
    params.gripper_motor = "motor";
    params.left_connecting_rod_joint = "left_joint";
    params.right_connecting_rod_joint = "right_joint";
    params.open_position = -1.0;
    params.close_position = 1.0;
    params.kp = 1.0;
    params.ki = 0.1;
    params.kd = 0.01;
    params.max_output = 2.0;
    params.max_integral = 1.0;
    params.static_friction = 0.1;
    params.hold_effort = 0.2;
    params.position_threshold = 0.05;
    params.position_reach_frames = 1;
    params.debug = false;
    return params;
}

}  // namespace

TEST(ConnectingRodGripperValidationTest, acceptsValidParameters)
{
    EXPECT_NO_THROW(core::validate_params(make_valid_params()));
}

TEST(ConnectingRodGripperValidationTest, rejectsEmptyJointNames)
{
    auto params = make_valid_params();
    params.gripper_motor.clear();
    EXPECT_THROW(core::validate_params(params), std::invalid_argument);

    params = make_valid_params();
    params.left_connecting_rod_joint.clear();
    EXPECT_THROW(core::validate_params(params), std::invalid_argument);

    params = make_valid_params();
    params.right_connecting_rod_joint.clear();
    EXPECT_THROW(core::validate_params(params), std::invalid_argument);
}

TEST(ConnectingRodGripperValidationTest, rejectsInvalidThresholdAndHoldEffort)
{
    auto params = make_valid_params();
    params.hold_effort = 0.0;
    EXPECT_THROW(core::validate_params(params), std::invalid_argument);

    params = make_valid_params();
    params.position_threshold = 0.0;
    EXPECT_THROW(core::validate_params(params), std::invalid_argument);

    params = make_valid_params();
    params.position_reach_frames = 0;
    EXPECT_THROW(core::validate_params(params), std::invalid_argument);
}

TEST(ConnectingRodGripperValidationTest, rejectsInvalidPositionRange)
{
    auto params = make_valid_params();
    params.close_position = params.open_position;
    EXPECT_THROW(core::validate_params(params), std::invalid_argument);

    params = make_valid_params();
    params.close_position = -2.0;
    EXPECT_THROW(core::validate_params(params), std::invalid_argument);
}
