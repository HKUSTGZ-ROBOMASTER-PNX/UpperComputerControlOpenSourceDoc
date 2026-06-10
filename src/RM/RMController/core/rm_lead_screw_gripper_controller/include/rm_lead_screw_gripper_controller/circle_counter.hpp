#ifndef RM_LEAD_SCREW_GRIPPER_CONTROLLER_CIRCLE_COUNTER_HPP_
#define RM_LEAD_SCREW_GRIPPER_CONTROLLER_CIRCLE_COUNTER_HPP_

#include <cmath>
#include <algorithm>

namespace RM_hardware_interface {

/**
 * @brief 圆周计数器，将周期性编码器信号展开为连续角度
 *
 * 处理编码器信号（如 [-π, π] 区间）到连续角度的多圈展开
 */
class CircleCounter {
public:
  CircleCounter() = default;

  /**
   * @brief 初始化圆周计数器
   *
   * @param period 编码器周期，通常为 2π（弧度）
   * @param reference_position 参考位置（置零点），单位弧度
   */
    void init(double period, double reference_position = 0.0) {
        period_ = period;
        reference_position_ = reference_position;
        last_position_ = reference_position;
        unwrapped_position_ = 0.0;
    }

  /**
   * @brief 更新编码器位置，返回展开后的连续位置
   *
   * @param current_position 当前编码器读数，单位弧度
   * @return 展开后的连续位置（相对于参考位置的偏移）
   */
    double update(double current_position) {
        // 计算相对于参考位置的角度差
        double delta = current_position - last_position_;

        // 处理周期性跳变（例如从 π 跳到 -π）
        if (delta > period_ / 2.0) {
        delta -= period_;
        } else if (delta < -period_ / 2.0) {
        delta += period_;
        }

        unwrapped_position_ += delta;
        last_position_ = current_position;

        return unwrapped_position_;
    }

  /**
   * @brief 获取当前展开后的连续位置
   *
   * @return 展开后的连续位置
   */
  double get_unwrapped() const { return unwrapped_position_; }

  /**
   * @brief 重置计数器
   *
   * @param reference_position 新的参考位置，默认为0
   */
    void reset(double reference_position = 0.0) {
        reference_position_ = reference_position;
        last_position_ = reference_position;
        unwrapped_position_ = 0.0;
    }

private:
    double period_ = 2.0 * M_PI;           // 编码器周期
    double reference_position_ = 0.0;      // 参考位置（置零点）
    double last_position_ = 0.0;           // 上一次更新的位置
    double unwrapped_position_ = 0.0;      // 展开后的连续位置
};

}  // namespace RM_hardware_interface

#endif  // RM_LEAD_SCREW_GRIPPER_CONTROLLER_CIRCLE_COUNTER_HPP_
