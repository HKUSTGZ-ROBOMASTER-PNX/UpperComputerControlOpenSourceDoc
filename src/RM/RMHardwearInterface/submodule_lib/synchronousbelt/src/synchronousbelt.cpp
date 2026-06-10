#include "synchronousbelt/synchronousbelt.hpp"

#include <stdexcept>
#include <cmath>

namespace RM_Synchronousbelt{

synchronousbelt::synchronousbelt(double ratio):ratio_(ratio){
    if(ratio_ <= 0){
        throw std::invalid_argument("Ratio must be greater than 0");
    }
}

PositionVelocity synchronousbelt::fromMotorToTarget(const PositionVelocity& motor_pos_vel) {

    if(first_loop_){
        previous_ok_position_ = motor_pos_vel.position;
        first_loop_ = false;
    }

    PositionVelocity target_pos_vel;
    double corrected_position = motor_pos_vel.position;

    if(std::abs(motor_pos_vel.position - previous_ok_position_) > M_PI){
        // 发生了跳变，进行位置修正
        if(motor_pos_vel.position > 0.0){
            corrected_position = previous_ok_position_ + (motor_pos_vel.position - M_PI);
        }
        else{
            corrected_position = previous_ok_position_ + (motor_pos_vel.position + M_PI);
        }
    }
    else{
        previous_ok_position_ = motor_pos_vel.position;
    }

    target_pos_vel.position = corrected_position / ratio_;
    target_pos_vel.velocity = motor_pos_vel.velocity / ratio_;

    target_pos_vel.position = loop_float_constrain(target_pos_vel.position, -M_PI, M_PI);

    return target_pos_vel;
}

PositionVelocity synchronousbelt::fromTargetToMotor(const PositionVelocity& target_pos_vel) const {
    PositionVelocity motor_pos_vel;
    motor_pos_vel.position = target_pos_vel.position * ratio_;
    motor_pos_vel.velocity = target_pos_vel.velocity * ratio_;

    motor_pos_vel.position = loop_float_constrain(motor_pos_vel.position, -M_PI, M_PI);

    return motor_pos_vel;
}

float loop_float_constrain(float input, float minValue, float maxValue){
    if (maxValue < minValue)
        return input; // 保持原样，因为输入的范围不合逻辑

    const float range = maxValue - minValue;

    if (range == 0.0f)
        return minValue; // 最大值和最小值相等时直接返回任一值

    float normalizedInput = input - minValue;

    normalizedInput = normalizedInput-range*int(normalizedInput/range);

    if (normalizedInput < 0)
        normalizedInput += range; // 确保结果非负

    return minValue + normalizedInput;
}

double synchronousbelt::fromTargetToMotorTorque(double target_torque) const {
    return target_torque / ratio_;
}

double synchronousbelt::fromMotorToTargetTorque(double motor_torque) const {
    return motor_torque * ratio_;
}

} // namespace RM_Synchronousbelt