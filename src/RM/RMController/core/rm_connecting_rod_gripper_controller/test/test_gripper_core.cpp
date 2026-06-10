#include "gtest/gtest.h"

#include "rm_connecting_rod_gripper_controller/gripper_core.hpp"

namespace core = RM_hardware_interface::rm_connecting_rod_gripper_controller;

TEST(ConnectingRodGripperCoreTest, transitionsAndHoldEffortFollowCommands)
{
    core::ConnectingRodGripperCore controller(
        core::CoreConfig{-1.0, 1.0, 0.35, 0.05, 1});
    const core::PidConfig pid{2.0, 0.0, 0.0, 10.0, 1.0, 0.1};

    controller.reset_for_activation();

    auto update = controller.update(-1.0, 0.0, 0.001, pid);
    EXPECT_EQ(update.state, core::GripperState::OPENED);
    EXPECT_DOUBLE_EQ(update.command_effort, 0.0);

    controller.command_close();
    update = controller.update(0.0, 0.0, 0.01, pid);
    EXPECT_EQ(update.state, core::GripperState::CLOSING);
    EXPECT_GT(update.command_effort, 0.0);

    update = controller.update(0.98, 0.0, 0.01, pid);
    EXPECT_EQ(update.state, core::GripperState::CLOSED);
    EXPECT_DOUBLE_EQ(update.command_effort, 0.35);

    controller.command_open();
    update = controller.update(0.0, 0.0, 0.01, pid);
    EXPECT_EQ(update.state, core::GripperState::OPENING);
    EXPECT_LT(update.command_effort, 0.0);

    update = controller.update(-0.99, 0.0, 0.01, pid);
    EXPECT_EQ(update.state, core::GripperState::OPENED);
    EXPECT_DOUBLE_EQ(update.command_effort, 0.0);
}

TEST(ConnectingRodGripperCoreTest, pidResetsOnCommandSwitch)
{
    core::ConnectingRodGripperCore controller(
        core::CoreConfig{-1.0, 1.0, 0.2, 0.01, 1});
    const core::PidConfig pid{1.0, 1.0, 0.0, 10.0, 10.0, 0.0};

    controller.reset_for_activation();
    controller.command_close();

    auto close_update = controller.update(0.0, 0.0, 1.0, pid);
    EXPECT_NEAR(close_update.pid_debug.integral_error, 1.0, 1e-9);
    EXPECT_GT(close_update.command_effort, 1.5);

    controller.command_open();
    auto open_update = controller.update(0.0, 0.0, 1.0, pid);
    EXPECT_LT(open_update.command_effort, -1.5);
    EXPECT_NEAR(open_update.pid_debug.integral_error, -1.0, 1e-9);
}

TEST(ConnectingRodGripperCoreTest, pidAppliesSaturationAndStaticFriction)
{
    core::PositionPid pid;
    const core::PidConfig config{1.0, 1.0, 0.5, 0.5, 0.25, 0.2};

    auto output = pid.compute(1.0, 0.0, 0.0, 1.0, config);
    EXPECT_DOUBLE_EQ(output.command_effort, 0.5);
    EXPECT_NEAR(output.pid_debug.integral_error, 0.25, 1e-9);
    EXPECT_NEAR(output.pid_debug.friction_term, 0.2, 1e-9);

    pid.reset();
    output = pid.compute(0.0, 0.0, 0.0, 1.0, config);
    EXPECT_DOUBLE_EQ(output.command_effort, 0.0);
    EXPECT_DOUBLE_EQ(output.pid_debug.friction_term, 0.0);
}

TEST(ConnectingRodGripperCoreTest, requiresConsecutiveFramesBeforeReached)
{
    core::ConnectingRodGripperCore controller(
        core::CoreConfig{-1.0, 1.0, 0.35, 0.05, 3});
    const core::PidConfig pid{2.0, 0.0, 0.0, 10.0, 1.0, 0.1};

    controller.reset_for_activation();

    auto update = controller.update(-1.0, 0.0, 0.001, pid);
    EXPECT_EQ(update.state, core::GripperState::OPENING);
    EXPECT_DOUBLE_EQ(update.command_effort, 0.0);

    update = controller.update(-1.0, 0.0, 0.001, pid);
    EXPECT_EQ(update.state, core::GripperState::OPENING);

    update = controller.update(-1.0, 0.0, 0.001, pid);
    EXPECT_EQ(update.state, core::GripperState::OPENED);
    EXPECT_DOUBLE_EQ(update.command_effort, 0.0);

    controller.command_close();
    update = controller.update(1.0, 0.0, 0.001, pid);
    EXPECT_EQ(update.state, core::GripperState::CLOSING);

    update = controller.update(1.2, 0.0, 0.001, pid);
    EXPECT_EQ(update.state, core::GripperState::CLOSING);

    update = controller.update(1.0, 0.0, 0.001, pid);
    EXPECT_EQ(update.state, core::GripperState::CLOSING);

    update = controller.update(1.0, 0.0, 0.001, pid);
    EXPECT_EQ(update.state, core::GripperState::CLOSING);

    update = controller.update(1.0, 0.0, 0.001, pid);
    EXPECT_EQ(update.state, core::GripperState::CLOSED);
    EXPECT_DOUBLE_EQ(update.command_effort, 0.35);
}
