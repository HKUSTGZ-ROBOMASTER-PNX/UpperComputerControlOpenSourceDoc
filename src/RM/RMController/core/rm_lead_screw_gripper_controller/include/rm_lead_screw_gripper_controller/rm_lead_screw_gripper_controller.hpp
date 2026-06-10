#ifndef RM_LEAD_SCREW_GRIPPER_CONTROLLER_RM_LEAD_SCREW_GRIPPER_CONTROLLER_HPP_
#define RM_LEAD_SCREW_GRIPPER_CONTROLLER_RM_LEAD_SCREW_GRIPPER_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>
#include <atomic>
#include <optional>

#include "controller_interface/controller_interface.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/float32.hpp"

#include "rm_lead_screw_gripper_controller/circle_counter.hpp"
#include "rm_watch_dog/rm_watch_dog.hpp"

// 参数库头文件（由 generate_parameter_library 生成）
#include "rm_lead_screw_gripper_controller/rm_lead_screw_gripper_controller_parameters.hpp"

namespace RM_hardware_interface {

// 置零状态枚举
enum class ZERO_STATE : int8_t {
  ZERO_FAIL = -1,           // 置零失败
  ZERO_INPROGRESS = 0,      // 置零中
  ZERO_OK = 1,              // 置零完成
  ZERO_FORCE = 2            // 强制置零
};

// 夹爪状态枚举
enum class GRIPPER_STATE : int8_t {
  IDLE = 0,        // 空闲状态
  OPENING = 1,     // 张开中
  CLOSING = 2,     // 夹紧中
  HOLDING = 3      // 保持夹紧
};

class RMLeadScrewGripperController : public controller_interface::ChainableControllerInterface {
public:
    RMLeadScrewGripperController();
    virtual ~RMLeadScrewGripperController() = default;

    // 生命周期函数
    controller_interface::CallbackReturn on_init() override;

    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state) override;

    // 接口配置
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    // export state interface
    std::vector<hardware_interface::StateInterface> on_export_state_interfaces() override;

    // export command interface
    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    // 主控制循环
    controller_interface::return_type update_and_write_commands(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

    controller_interface::return_type update_reference_from_subscribers(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

    bool on_set_chained_mode(bool chained_mode) override;

private:
    // 参数管理
    std::shared_ptr<rm_lead_screw_gripper_controller::ParamListener> param_listener_;
    rm_lead_screw_gripper_controller::Params params_;

    // 接口索引常量
    static constexpr int READ_MOTOR_POSITION_INDEX = 0;
    static constexpr int READ_MOTOR_VELOCITY_INDEX = 1;
    static constexpr int READ_MOTOR_EFFORT_INDEX = 2;
    static constexpr int WRITE_MOTOR_EFFORT_INDEX = 0;

    // 电机状态
    double motor_position_ = 0.0;
    double motor_velocity_ = 0.0;
    double motor_effort_ = 0.0;
    double motor_expand_position_ = 0.0;  // 圆周计数器展开后的位置

    // 虚拟关节状态（两个夹爪对称）

    // 上一时刻夹爪位置参数
    double last_gripper_position_ = 0.0;

    double gripper_position_ = 0.0;
    double gripper_velocity_ = 0.0;
    double gripper_effort_ = 0.0;

    // 命令值
    double motor_command_effort_ = 0.0;  // 电机力矩命令

    // 状态机
    std::atomic<ZERO_STATE> zero_state_{ZERO_STATE::ZERO_FAIL};
    std::atomic<GRIPPER_STATE> gripper_state_{GRIPPER_STATE::IDLE};
    std::atomic<bool> zero_commanded_{false};
    rclcpp::Time zero_start_time_;
    // 置零堵转检测计数器
    int stall_detect_counter_ = 0;  // 置零堵转检测计数器
    double last_motor_expand_position_ = 0.0;  // 上一帧展开位置

    // 夹紧检测相关
    int close_stall_counter_ = 0;  // 夹紧堵转检测计数器

    // 张开检测相关
    int open_stall_counter_ = 0;  // 张开堵转检测计数器

    // 工具类
    std::shared_ptr<CircleCounter> circle_counter_;
    std::shared_ptr<RM_hardware_interface::Watchdog> watch_dog_;

    // 订阅和发布
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> open_command_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> close_command_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float64>> effort_command_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> zero_subscriber_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> force_zero_subscriber_;

    realtime_tools::RealtimeBuffer<double> effort_command_buffer_;

    std::atomic<bool> zero_state_has_subscribers_cache_{false};
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr zero_state_raw_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>> zero_state_publisher_;

    std::atomic<bool> gripper_state_has_subscribers_cache_{false};
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr gripper_state_raw_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>> gripper_state_publisher_;
    rclcpp::TimerBase::SharedPtr subscription_refresh_timer_;

    // export state command interface
    double gripper_left_position_ = 0.0;
    double gripper_right_position_ = 0.0;
    double gripper_left_velocity_ = 0.0;
    double gripper_right_velocity_ = 0.0;
    double gripper_left_effort_ = 0.0;
    double gripper_right_effort_ = 0.0;

    // Debug 发布者
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>
        debug_motor_position_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>
        debug_motor_velocity_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>
        debug_motor_effort_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>
        debug_gripper_position_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>
        debug_gripper_velocity_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>
        debug_gripper_effort_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>
        debug_command_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>
        debug_motor_command_publisher_;

    // 回调函数
    void open_command_callback_(const std_msgs::msg::Bool::ConstSharedPtr msg);
    void close_command_callback_(const std_msgs::msg::Bool::ConstSharedPtr msg);
    void effort_command_callback_(const std_msgs::msg::Float64::ConstSharedPtr msg);
    void zero_callback_(const std_msgs::msg::Bool::ConstSharedPtr msg);
    void force_zero_callback_(const std_msgs::msg::Bool::ConstSharedPtr msg);

    // 状态处理函数
    void process_zero_inprogress_();
    void process_zero_ok_();
    void process_zero_fail_();
    void process_zero_force_();
    
    // 夹爪状态处理函数
    void process_gripper_opening_();
    void process_gripper_closing_();
    void process_gripper_holding_();
    void process_gripper_idle_();

    // 工具函数
    void publish_debug_info_();

    // 更新夹爪状态函数
    bool update_gripper_state_();

    // 参数推导函数
    void fill_default_parameters_();
    void refresh_subscription_caches_();
};

}  // namespace RM_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    RM_hardware_interface::RMLeadScrewGripperController,
    controller_interface::ChainableControllerInterface);

#endif  // RM_LEAD_SCREW_GRIPPER_CONTROLLER_RM_LEAD_SCREW_GRIPPER_CONTROLLER_HPP_
