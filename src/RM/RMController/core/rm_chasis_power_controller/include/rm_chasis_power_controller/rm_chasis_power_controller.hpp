#ifndef rm_chasis_power_controller_HPP_
#define rm_chasis_power_controller_HPP_

#include <chrono>
#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>
#include <mutex>

#include "realtime_tools/realtime_publisher.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/bool.hpp"

#include "rm_chasis_power_controller/rm_chasis_power_controller_parameters.hpp"
#include "rm_chasis_power_controller/motor_power_control.hpp"

namespace RM_hardware_interface{

class RMChasisPowerController : public controller_interface::ChainableControllerInterface{
public:

    RMChasisPowerController()=default;
    ~RMChasisPowerController()=default;

    controller_interface::CallbackReturn on_init() override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::return_type update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    std::vector<hardware_interface::StateInterface> on_export_state_interfaces() override{return {};}

    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    // parameters
    std::shared_ptr<rm_chasis_power_controller::ParamListener> param_listener_;
    rm_chasis_power_controller::Params params_;

    // 电机名字
    std::vector<std::string> motor_names_;

    int motor_count_{0};

    // 电机功率模型
    std::vector<std::shared_ptr<MotorPowerControl>> motor_power_models_;

    // 复用的热路径缓冲，避免每周期分配
    std::vector<double> current_state_velocities_;
    std::vector<double> current_ref_efforts_;
    std::vector<double> adjusted_effort_commands_;
    std::vector<double> estimated_powers_;

    // 功率限制订阅者
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr power_limit_subscriber_;

    std::atomic<double> power_limit_{0.0};

    // 是否有真实功率
    bool has_real_power_{false};

    // debug
    bool debug_{false};

    // 总功率限制pub
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> total_power_limit_publisher_;
    // 预测总功率pub
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> total_power_estimate_publisher_;
    // 实际总功率pub
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> total_real_power_publisher_;


    // 功率估计值发布者
    std::vector<std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>> power_estimate_publishers_;
    // 上游控制器输入
    std::vector<std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>> effort_command_publishers_;
    // 实际下发力矩
    std::vector<std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>> effort_cal_publishers_;
    // 转速pub
    std::vector<std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>> speed_publishers_;

}; // class RMChasisPowerController



} // namespace RM_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RMChasisPowerController, controller_interface::ChainableControllerInterface);


#endif // rm_chasis_power_controller_HPP_
