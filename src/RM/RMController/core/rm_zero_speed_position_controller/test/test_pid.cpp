#include <gtest/gtest.h>
#include "rm_zero_speed_position_controller/rm_zero_speed_pid.hpp"

using RM_hardware_interface::ZSPidController;

// Test 1: P-only control
TEST(ZSPidControllerTest, ProportionalOnly) {
    ZSPidController pid;
    pid.init(2.0, 0.0, 0.0, 100.0, 100.0, 1.0, 1.0);
    double out = pid.calculate(0.0, 1.0, 0.01);
    EXPECT_NEAR(out, 2.0, 0.01);
    EXPECT_NEAR(pid.get_proportional(), 2.0, 0.01);
    EXPECT_NEAR(pid.get_integral(), 0.0, 0.01);
}

// Test 2: PI control with integral accumulation
TEST(ZSPidControllerTest, IntegralAccumulation) {
    ZSPidController pid;
    pid.init(1.0, 0.5, 0.0, 100.0, 10.0, 1.0, 1.0);
    pid.calculate(0.0, 1.0, 0.1);
    pid.calculate(0.0, 1.0, 0.1);
    pid.calculate(0.0, 1.0, 0.1);
    EXPECT_GT(pid.get_integral(), 0.0); // integral should have accumulated
}

// Test 3: Integral clamping at integral_limit
TEST(ZSPidControllerTest, IntegralClamp) {
    ZSPidController pid;
    pid.init(1.0, 100.0, 0.0, 100.0, 2.0, 1.0, 1.0);
    for (int i = 0; i < 100; i++) {
        pid.calculate(0.0, 1.0, 0.01);
    }
    EXPECT_LE(pid.get_integral(), 2.0);
    EXPECT_GE(pid.get_integral(), -2.0);
}

// Test 4: Output clamping
TEST(ZSPidControllerTest, OutputClamp) {
    ZSPidController pid;
    pid.init(100.0, 0.0, 0.0, 5.0, 100.0, 1.0, 1.0);
    double out = pid.calculate(0.0, 1.0, 0.01);
    EXPECT_LE(out, 5.0);
    EXPECT_GE(out, -5.0);
}

// Test 5: Derivative on measurement — first call D=0
TEST(ZSPidControllerTest, DerivativeOnMeasurementFirstCall) {
    ZSPidController pid;
    pid.init(0.0, 0.0, 10.0, 100.0, 100.0, 1.0, 1.0);
    pid.calculate(0.0, 1.0, 0.01);
    EXPECT_NEAR(pid.get_derivative(), 0.0, 0.01);
}

// Test 6: Derivative on measurement — reacts to measurement change
TEST(ZSPidControllerTest, DerivativeOnMeasurementReacts) {
    ZSPidController pid;
    pid.init(0.0, 0.0, 10.0, 100.0, 100.0, 1.0, 1.0);
    pid.calculate(0.0, 0.0, 0.01);
    pid.calculate(1.0, 0.0, 0.01);
    EXPECT_LT(pid.get_derivative(), 0.0); // measurement increased, D should be negative
}

// Test 7: Reset clears state
TEST(ZSPidControllerTest, Reset) {
    ZSPidController pid;
    pid.init(1.0, 1.0, 1.0, 100.0, 100.0, 1.0, 1.0);
    pid.calculate(0.0, 1.0, 0.01);
    pid.reset();
    EXPECT_NEAR(pid.get_output(), 0.0, 0.01);
    EXPECT_NEAR(pid.get_integral(), 0.0, 0.01);
    pid.calculate(0.0, 1.0, 0.01);
    EXPECT_NEAR(pid.get_derivative(), 0.0, 0.01); // D=0 after reset (first call)
}

// Test 8: Piecewise integral — large error reduces integral
TEST(ZSPidControllerTest, PiecewiseIntegralLargeError) {
    ZSPidController pid;
    pid.init(0.0, 10.0, 0.0, 100.0, 100.0, 5.0, 0.1);
    pid.calculate(0.0, 10.0, 0.01); // error=10 > threshold=5, gain=0.1
    // integral should be ki * error * dt * segment_gain = 10 * 10 * 0.01 * 0.1 = 0.1
    EXPECT_NEAR(pid.get_integral(), 0.10, 0.05);
}

// Test 9: Piecewise integral — small error normal
TEST(ZSPidControllerTest, PiecewiseIntegralSmallError) {
    ZSPidController pid;
    pid.init(0.0, 10.0, 0.0, 100.0, 100.0, 5.0, 1.0);
    pid.calculate(0.0, 1.0, 0.01); // error=1 < threshold=5, normal gain
    EXPECT_NEAR(pid.get_integral(), 0.10, 0.05);
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
