#include "rm_zero_speed_position_controller/rm_zero_speed_pid.hpp"
#include <cmath> // for std::fabs

namespace RM_hardware_interface {

// Constructor: initialize all members to 0.0
ZSPidController::ZSPidController() {
    // Explicitly zero all members (defensive)
    kp_ = ki_ = kd_ = 0.0;
    max_output_ = 0.0;
    integral_limit_ = 0.0;
    segment_threshold_ = 0.0;
    segment_gain_ = 0.0;
    integral_sum_ = 0.0;
    prev_error_ = 0.0;
    prev_measurement_ = 0.0;
    last_p_ = 0.0;
    last_d_ = 0.0;
    last_output_ = 0.0;
    first_call_ = true;
}

// Configure gains and limits, and reset internal state
void ZSPidController::init(double kp, double ki, double kd,
                          double max_output,
                          double integral_limit,
                          double segment_threshold,
                          double segment_gain) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    max_output_ = max_output;
    integral_limit_ = integral_limit;
    segment_threshold_ = segment_threshold;
    segment_gain_ = segment_gain;

    reset();
}

// Reset integral and historical values
void ZSPidController::reset() {
    integral_sum_ = 0.0;
    prev_error_ = 0.0;
    prev_measurement_ = 0.0;
    last_p_ = 0.0;
    last_d_ = 0.0;
    last_output_ = 0.0;
    first_call_ = true;
}

// Core calculation: pre-activation integral, derivative-on-measurement, clamped output
double ZSPidController::calculate(double measurement, double setpoint, double dt) {
    // Current error
    double error = setpoint - measurement;

    // Proportional term
    double P = kp_ * error;
    last_p_ = P;

    // Integral term (pre-activation)
    double I_increment = 0.0;
    if (dt > 0.0) {
        I_increment = ki_ * error * dt;
        // If error magnitude exceeds threshold, scale increment by segment_gain_ (0.0-1.0)
        if (std::fabs(error) > segment_threshold_) {
            I_increment *= segment_gain_;
        }
        integral_sum_ += I_increment;
        // Clamp integral_sum_ to [-integral_limit_, integral_limit_]
        if (integral_sum_ > integral_limit_) integral_sum_ = integral_limit_;
        if (integral_sum_ < -integral_limit_) integral_sum_ = -integral_limit_;
    }

    // Derivative-on-measurement term: D = -kd * ((measurement - prev_measurement) / dt)
    double D = 0.0;
    if (dt > 0.0 && !first_call_) {
        D = -kd_ * ((measurement - prev_measurement_) / dt);
    }
    last_d_ = D;
    first_call_ = false;

    // Total output before clamping
    double total = P + integral_sum_ + D;

    // Clamp output to [-max_output_, max_output_]
    if (total > max_output_) total = max_output_;
    if (total < -max_output_) total = -max_output_;

    // Persist last output and measurement for next iteration
    last_output_ = total;
    prev_measurement_ = measurement;
    prev_error_ = error;

    return last_output_;
}

double ZSPidController::get_proportional() const {
    return last_p_;
}

double ZSPidController::get_integral() const {
    return integral_sum_;
}

double ZSPidController::get_derivative() const {
    return last_d_;
}

double ZSPidController::get_output() const {
    return last_output_;
}

double ZSPidController::get_error() const {
    return prev_error_;
}

} // namespace RM_hardware_interface
