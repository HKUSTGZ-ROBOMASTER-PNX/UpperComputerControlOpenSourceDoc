#ifndef RM_RACK_PINIONS_ONEFIXED_CONTROLLER__VELOCITY_PID_HPP_
#define RM_RACK_PINIONS_ONEFIXED_CONTROLLER__VELOCITY_PID_HPP_

#include <algorithm>
#include <atomic>
#include <cmath>

namespace RM_hardware_interface
{

    class VelocityPid {
public:
        struct DebugState
        {
            double error = 0.0;
            double p_term = 0.0;
            double i_term = 0.0;
            double d_term = 0.0;
            double output = 0.0;
            double integral_state = 0.0;
        };

        void reset()
        {
            initialized_ = false;
            previous_error_ = 0.0;
            previous_measurement_ = 0.0;
            integral_state_ = 0.0;
            debug_state_ = DebugState{};
        }

        double compute(double target, double measured, double dt)
        {
            if (!std::isfinite(target) || !std::isfinite(measured)) {
                reset();
                return 0.0;
            }

            if (!std::isfinite(dt) || dt <= 0.0) {
                dt = 0.0;
            }

            double error = target - measured;
            const double dead_band = dead_band_.load(std::memory_order_relaxed);
            if (dead_band > 0.0 && std::abs(error) < dead_band) {
                error = 0.0;
            }

            const double kp = kp_.load(std::memory_order_relaxed);
            const double ki = ki_.load(std::memory_order_relaxed);
            const double kd = kd_.load(std::memory_order_relaxed);
            const bool derivative_on_measurement =
              derivative_on_measurement_.load(std::memory_order_relaxed);

            const double p_term = kp * error;

            if (initialized_ && dt > 0.0) {
                integral_state_ += 0.5 * (error + previous_error_) * dt;
                integral_state_ = clamp_integral_(integral_state_);
            }

            double i_term = ki * integral_state_;

            double d_term = 0.0;
            if (initialized_ && dt > 0.0) {
                if (derivative_on_measurement) {
                    d_term = -kd * (measured - previous_measurement_) / dt;
                } else {
                    d_term = kd * (error - previous_error_) / dt;
                }
            }

            const double unclamped_output = p_term + i_term + d_term;
            double output = clamp_output_(unclamped_output);

            if (std::abs(output - unclamped_output) > 1e-9 && std::abs(ki) > 1e-9) {
                integral_state_ -= (unclamped_output - output) / ki;
                integral_state_ = clamp_integral_(integral_state_);
                i_term = ki * integral_state_;
                output = clamp_output_(p_term + i_term + d_term);
            }

            initialized_ = true;
            previous_error_ = error;
            previous_measurement_ = measured;

            debug_state_.error = error;
            debug_state_.p_term = p_term;
            debug_state_.i_term = i_term;
            debug_state_.d_term = d_term;
            debug_state_.output = output;
            debug_state_.integral_state = integral_state_;

            return output;
        }

        const DebugState & get_debug_state() const
        {
            return debug_state_;
        }

        void set_kp(double value) {kp_.store(value, std::memory_order_relaxed);}
        void set_ki(double value) {ki_.store(value, std::memory_order_relaxed);}
        void set_kd(double value) {kd_.store(value, std::memory_order_relaxed);}
        void set_dead_band(double value) {dead_band_.store(value, std::memory_order_relaxed);}
        void set_integral_limit(double value)
        {
            integral_limit_.store(value, std::memory_order_relaxed);
        }
        void set_max_output(double value) {max_output_.store(value, std::memory_order_relaxed);}
        void set_derivative_on_measurement(bool value)
        {
            derivative_on_measurement_.store(value, std::memory_order_relaxed);
        }

private:
        double clamp_integral_(double value) const
        {
            const double limit = integral_limit_.load(std::memory_order_relaxed);
            if (limit <= 0.0 || !std::isfinite(limit)) {
                return value;
            }
            return std::clamp(value, -limit, limit);
        }

        double clamp_output_(double value) const
        {
            const double limit = max_output_.load(std::memory_order_relaxed);
            if (limit <= 0.0 || !std::isfinite(limit)) {
                return value;
            }
            return std::clamp(value, -limit, limit);
        }

        std::atomic<double> kp_{0.0};
        std::atomic<double> ki_{0.0};
        std::atomic<double> kd_{0.0};
        std::atomic<double> dead_band_{0.0};
        std::atomic<double> integral_limit_{0.0};
        std::atomic<double> max_output_{0.0};
        std::atomic<bool> derivative_on_measurement_{false};

        bool initialized_ = false;
        double previous_error_ = 0.0;
        double previous_measurement_ = 0.0;
        double integral_state_ = 0.0;
        DebugState debug_state_{};
    };

}  // namespace RM_hardware_interface

#endif  // RM_RACK_PINIONS_ONEFIXED_CONTROLLER__VELOCITY_PID_HPP_
