#pragma once

namespace RM_hardware_interface {

// Lightweight custom PID controller used for both position and speed loops.
// Features: pre-activation integral with conditional segment gain, derivative-on-measurement,
// and simple output clamping without external dependencies.
class ZSPidController {
public:
    ZSPidController();
    ~ZSPidController() = default;

    // Configure PID gains and limits. The segment_threshold and segment_gain control
    // how the integral term behaves for large errors:
    // - If |error| > segment_threshold, the integral increment is scaled by segment_gain
    //   (0.0 - 1.0). Otherwise, the standard ki * error * dt increment is used.
    void init(double kp, double ki, double kd,
              double max_output,
              double integral_limit,
              double segment_threshold,
              double segment_gain);

    // Reset integral state and derivative history
    void reset();

    // Calculate PID output using derivative-on-measurement strategy
    // measurement: current process value
    // setpoint: desired target value
    // dt: time step in seconds
    double calculate(double measurement, double setpoint, double dt);

    // Accessors for debugging/diagnostics
    double get_proportional() const;
    double get_integral() const;
    double get_derivative() const;
    double get_output() const;
    double get_error() const;

private:
    // PID gains and limits
    double kp_ {0.0};
    double ki_ {0.0};
    double kd_ {0.0};
    double max_output_ {0.0};
    double integral_limit_ {0.0};
    double segment_threshold_ {0.0};
    double segment_gain_ {0.0};

    // State
    double integral_sum_ {0.0};
    double prev_error_ {0.0};
    double prev_measurement_ {0.0};
    double last_p_ {0.0};
    double last_d_ {0.0};
    double last_output_ {0.0};
    bool first_call_ {true};
};

} // namespace RM_hardware_interface
