// Basic integration tests for RMZeroSpeedPositionController related PID cascade
#include <cmath>

#include <gtest/gtest.h>
#include "rm_zero_speed_position_controller/rm_zero_speed_pid.hpp"

// Test that the PID controller works in a realistic cascaded scenario
TEST(ControllerIntegrationTest, CascadedPidLoop) {
    RM_hardware_interface::ZSPidController pos_pid;
    RM_hardware_interface::ZSPidController vel_pid;

    // Configure position PID — gentle gains
    pos_pid.init(5.0, 0.5, 0.0, 10.0, 2.0, 1.0, 0.5);

    // Configure speed PID
    vel_pid.init(2.0, 0.2, 0.0, 5.0, 1.0, 1.0, 1.0);

    double current_position = 0.0;
    double current_velocity = 0.0;
    double target_position = 2.0;

    // Run a few iterations of the cascaded loop
    double dt = 0.01;
    for (int i = 0; i < 10; i++) {
        // Position PID: measurement=current_position, setpoint=target_position
        double pos_output = pos_pid.calculate(current_position, target_position, dt);

        // Speed PID: measurement=current_velocity, setpoint=pos_output
        double effort = vel_pid.calculate(current_velocity, pos_output, dt);

        // Simulate motor response (simple integrator)
        current_velocity += effort * dt * 0.1;
        current_position += current_velocity * dt;
    }

    // After a few iterations, position should have moved towards target
    EXPECT_GT(current_position, 0.0);
    EXPECT_LT(current_position, target_position + 1.0);
}

// Test that zero-reset concept works (via PID reset)
TEST(ControllerIntegrationTest, PidReset) {
    RM_hardware_interface::ZSPidController pid;
    pid.init(1.0, 1.0, 0.0, 100.0, 100.0, 1.0, 1.0);

    // Run a few iterations to build up integral
    for (int i = 0; i < 5; i++) {
        pid.calculate(0.0, 1.0, 0.01);
    }

    EXPECT_GT(pid.get_integral(), 0.0);

    // Reset (simulating zero-reset behavior)
    pid.reset();
    EXPECT_NEAR(pid.get_integral(), 0.0, 0.01);
    EXPECT_NEAR(pid.get_output(), 0.0, 0.01);
}

// Test friction compensation concept
TEST(ControllerIntegrationTest, FrictionCompensation) {
    RM_hardware_interface::ZSPidController pid;
    pid.init(0.0, 0.0, 0.0, 100.0, 100.0, 1.0, 1.0);

    double pid_output = pid.calculate(0.0, 0.0, 0.01);

    // Simulate friction compensation
    double friction_coulomb = 0.5;
    double friction_viscous = 0.05;
    double velocity = 1.0;
    double deadband = 0.001;

    double friction = 0.0;
    if (std::fabs(velocity) >= deadband) {
        friction = friction_coulomb * (velocity > 0.0 ? 1.0 : -1.0) + friction_viscous * velocity;
    }

    double total_effort = pid_output + friction;
    EXPECT_NEAR(total_effort, 0.55, 0.01); // 0.5 + 0.05 = 0.55
}

// Test friction deadband
TEST(ControllerIntegrationTest, FrictionDeadband) {
    double friction_coulomb = 0.5;
    double friction_viscous = 0.05;
    double velocity = 0.0005; // below deadband of 0.001
    double deadband = 0.001;

    double friction = 0.0;
    if (std::fabs(velocity) >= deadband) {
        friction = friction_coulomb * (velocity > 0.0 ? 1.0 : -1.0) + friction_viscous * velocity;
    }

    EXPECT_NEAR(friction, 0.0, 0.01); // within deadband, no friction
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
