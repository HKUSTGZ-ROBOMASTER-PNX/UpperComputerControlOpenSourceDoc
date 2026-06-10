#ifndef RM_RACK_PINIONS_ONEFIXED_CONTROLLER__CIRCLE_COUNTER_HPP_
#define RM_RACK_PINIONS_ONEFIXED_CONTROLLER__CIRCLE_COUNTER_HPP_

#include <cmath>
#include <stdexcept>

namespace RM_hardware_interface
{

    class CircleCounter {
public:
        explicit CircleCounter(double maximum_rotational_range = 2.0 * M_PI)
          : initialized_(false),
            prev_angle_(0.0),
            continuous_angle_(0.0),
            base_angle_(0.0),
            maximum_rotational_range_(maximum_rotational_range),
            half_range_(maximum_rotational_range / 2.0)
        {
            if (maximum_rotational_range_ <= 0.0 || !std::isfinite(maximum_rotational_range_)) {
                throw std::invalid_argument("Maximum rotational range must be finite and positive");
            }
        }

        void reset(double initial_angle = 0.0)
        {
            prev_angle_ = initial_angle;
            continuous_angle_ = 0.0;
            base_angle_ = initial_angle;
            initialized_ = true;
        }

        double update(double angle)
        {
            if (!std::isfinite(angle)) {
                throw std::invalid_argument("Angle must be finite");
            }

            if (!initialized_) {
                reset(angle);
                return 0.0;
            }

            double delta = angle - prev_angle_;
            while (delta > half_range_) {
                delta -= maximum_rotational_range_;
            }
            while (delta < -half_range_) {
                delta += maximum_rotational_range_;
            }

            if (std::abs(delta) > half_range_ * 0.95) {
                delta = 0.0;
            }

            continuous_angle_ += delta;
            prev_angle_ = angle;
            return continuous_angle_;
        }

        double get_unwrapped() const
        {
            return continuous_angle_;
        }

        double get_base_angle() const
        {
            return base_angle_;
        }

private:
        bool initialized_;
        double prev_angle_;
        double continuous_angle_;
        double base_angle_;
        double maximum_rotational_range_;
        double half_range_;
    };

}  // namespace RM_hardware_interface

#endif  // RM_RACK_PINIONS_ONEFIXED_CONTROLLER__CIRCLE_COUNTER_HPP_
