#ifndef RM_CHASIS_POWER_CONTROLLER_PARAM_FIT_CONTROLLER_HPP_
#define RM_CHASIS_POWER_CONTROLLER_PARAM_FIT_CONTROLLER_HPP_

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <Eigen/Dense>

#include "realtime_tools/realtime_publisher.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "controller_interface/controller_interface.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_srvs/srv/empty.hpp"

#include "rm_chasis_power_controller/rls_fitter.hpp"

namespace RM_hardware_interface {

/**
 * @brief 参数拟合控制器
 * 
 * 向单个电机发送正弦波力矩命令，通过在线RLS拟合电机功率模型参数
 * 
 */
class ParamFitController : public controller_interface::ChainableControllerInterface {
public:
    ParamFitController() = default;
    ~ParamFitController() = default;

    controller_interface::CallbackReturn on_init() override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    std::vector<hardware_interface::StateInterface> on_export_state_interfaces() override{return {};}

    controller_interface::return_type update_and_write_commands(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time &, const rclcpp::Duration &) override {return controller_interface::return_type::OK;};

private:
    /**
     * @brief 重置拟合器的回调函数
     */
    void handle_reset_fit(
        const std::shared_ptr<std_srvs::srv::Empty::Request>,
        std::shared_ptr<std_srvs::srv::Empty::Response>);

    /**
     * @brief 计算正弦波力矩命令
     */
    double compute_sine_command(double elapsed_time);

    /**
     * @brief 获取力矩命令（根据模式返回正弦波或外部输入）
     */
    double get_torque_command(double elapsed_time);

    /**
     * @brief 外部Topic订阅回调
     */
    void torque_command_callback(const std_msgs::msg::Float64::SharedPtr msg);

    /**
     * @brief 计算预估功率
     */
    double estimate_power(double omega, double tau_state);

    // ===== 控制器参数 =====
    std::string motor_name_;
    std::string motor_position_state_name_;
    std::string motor_velocity_state_name_;
    std::string motor_effort_state_name_;
    std::string motor_power_state_name_;
    std::string motor_effort_command_name_;
    std::string export_ref_name_;
    
    double sine_amplitude_{5.0};
    double sine_frequency_{1.0};
    double sine_offset_{0.0};
    double rls_lambda_{0.99};
    double rls_initial_p_{100.0};
    double initial_k1_{1.0e-5};
    double initial_k2_{0.1};
    double initial_alpha_{1.0e-3};
    
    // ===== 输入模式配置 =====
    enum class InputMode {
        SINE_WAVE = 0,      // 正弦波模式
        EXTERNAL_TOPIC = 1  // 外部Topic模式
    };
    InputMode input_mode_{InputMode::SINE_WAVE};
    std::string torque_command_topic_name_{"torque_command"};
    
    // ===== 外部输入相关 =====
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr torque_command_subscriber_;
    std::atomic<double> external_torque_command_{0.0};

    // ===== 接口索引常量 =====
    static constexpr int POSITION_STATE_INDEX = 0;
    static constexpr int VELOCITY_STATE_INDEX = 1;
    static constexpr int EFFORT_STATE_INDEX = 2;
    static constexpr int POWER_STATE_INDEX = 3;
    static constexpr int EFFORT_COMMAND_INDEX = 0;
    static constexpr int EXPORT_COMMAND_INTERFACE_SIZE = 0;

    // ===== RLS拟合器 =====
    std::unique_ptr<RLSFitter> rls_fitter_;

    // ===== 实时发布器 =====
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> param_k1_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> param_k2_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> param_alpha_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> fit_error_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> motor_velocity_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> motor_effort_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> command_effort_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> power_measured_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> power_estimated_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> mechanical_power_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> loss_power_publisher_;


    // ===== 新增：层级化topic发布 =====
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> state_velocity_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> ref_effort_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> state_effort_publisher_;

    // ===== 清零服务 =====
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_fit_service_;

    // ===== 时间追踪 =====
    rclcpp::Time last_publish_time_;
    rclcpp::Time controller_start_time_;

    bool chainable_ = false;
};

}  // namespace RM_hardware_interface

#endif  // RM_CHASIS_POWER_CONTROLLER_PARAM_FIT_CONTROLLER_HPP_
