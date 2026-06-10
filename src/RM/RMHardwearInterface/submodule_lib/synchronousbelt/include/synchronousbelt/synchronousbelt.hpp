#include <vector>

#ifndef SYNCHRONOUSBELT_SYNCHRONOUSBELT_HPP
#define SYNCHRONOUSBELT_SYNCHRONOUSBELT_HPP

namespace RM_Synchronousbelt{

struct PositionVelocity{
    double position;
    double velocity;
};

class synchronousbelt{
public:
    synchronousbelt(double ratio);

    /**
     * @brief 输入电机轴位置速度，输出目标轴位置速度
     * 
     * @param motor_pos_vel 
     * @return PositionVelocity 
     */
    PositionVelocity fromMotorToTarget(const PositionVelocity& motor_pos_vel);

    /**
     * @brief 输入目标轴位置速度，输出电机轴位置速度
     * 
     * @param target_pos_vel 
     * @return PositionVelocity 
     */
    PositionVelocity fromTargetToMotor(const PositionVelocity& target_pos_vel) const;

    /**
     * @brief 输入目标轴力矩，输出电机轴力矩
     * 
     * @param target_torque 
     * @return double 
     */
    double fromTargetToMotorTorque(double target_torque) const;

    /**
     * @brief 输入电机轴力矩，输出目标轴力矩
     * 
     * @param motor_torque 
     * @return double 
     */
    double fromMotorToTargetTorque(double motor_torque) const;

private:
    // 同步带的传动比，输出轴半径/电机轴半径
    double ratio_; 

    double previous_ok_position_;
    bool first_loop_ = true;
};

inline float loop_float_constrain(float input, float minValue, float maxValue);
}// namespace RM_Synchronousbelt

#endif // SYNCHRONOUSBELT_SYNCHRONOUSBELT_HPP