#ifndef RM_CHASIS_POWER_CONTROLLER_MOTOR_POWER_CONTROL_HPP_
#define RM_CHASIS_POWER_CONTROLLER_MOTOR_POWER_CONTROL_HPP_

#include <cmath>

namespace RM_hardware_interface{

/**
 * @brief 单个电机控制模型
 * 
 */
class MotorPowerControl{

public:

    MotorPowerControl(
        const double & k1,
        const double & k2,
        const double & alpha
    ):k1_(k1),k2_(k2),alpha_(alpha){}

    /**
     * @brief 更新当前状态
     * 
     * @param current_speed 
     * @param current_effort 
     */
    void update_state(
        const double & current_speed,
        const double & current_effort
    ){
        current_speed_state_ = current_speed;
        current_effort_ref_ = current_effort;
        current_power_estimate_ = (
            k1_ * current_speed_state_ * current_speed_state_ + 
            k2_ * current_effort_ref_ * current_effort_ref_ + 
            alpha_ +
            current_speed_state_ * current_effort_ref_
        );
    }

    /**
     * @brief 根据速度和期望力矩计算功率
     * 
     * @return double 功率，单位 W
     */
    double estimate_power(){
        return current_power_estimate_;
    }

    /**
     * @brief 根据期望功率计算期望力矩
     * 
     * @param speed 电机速度，单位 rad/s
     * @return double 功率，单位 W
     */
    double get_expect_effort(
        const double & input_power
    ){

        // 如果自己在做负功率，直接返回当前力矩
        if(current_power_estimate_ < 0){
            return current_effort_ref_;
        }

        double a = k2_;
        double b = current_speed_state_;
        double c = k1_ * current_speed_state_ * current_speed_state_ + alpha_ - input_power;

        double discriminant = b * b - 4 * a * c;
        if (discriminant < 0) {
            return current_effort_ref_;
        }

        double sqrt_discriminant = std::sqrt(discriminant);
        double effort1 = (-b + sqrt_discriminant) / (2 * a);
        double effort2 = (-b - sqrt_discriminant) / (2 * a);

        return (std::abs(effort1 - current_effort_ref_) < std::abs(effort2 - current_effort_ref_)) ? effort1 : effort2;
    }

private:

    // 用于转速二次项的系数
    double k1_{0.0};
    // 用于电流二次项的系数
    double k2_{0.0};
    // 静态功率
    double alpha_{0.0};

    double current_power_estimate_{0.0};

    double current_speed_state_{0.0};
    double current_effort_ref_{0.0};

}; // class MotorPowerControl

} // namespace RM_hardware_interface

#endif // RM_CHASIS_POWER_CONTROLLER_MOTOR_POWER_CONTROL_HPP_