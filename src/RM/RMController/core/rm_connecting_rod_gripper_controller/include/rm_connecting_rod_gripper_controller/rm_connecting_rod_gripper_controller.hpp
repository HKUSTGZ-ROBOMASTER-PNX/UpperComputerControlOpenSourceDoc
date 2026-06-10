#ifndef RM_CONNECTING_ROD_GRIPPER_CONTROLLER__RM_CONNECTING_ROD_GRIPPER_CONTROLLER_HPP_
#define RM_CONNECTING_ROD_GRIPPER_CONTROLLER__RM_CONNECTING_ROD_GRIPPER_CONTROLLER_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int8.hpp"

#include "rm_connecting_rod_gripper_controller/gripper_core.hpp"
#include "rm_connecting_rod_gripper_controller/rm_connecting_rod_gripper_controller_parameters.hpp"

namespace RM_hardware_interface
{

class RMConnectingRodGripperController : public controller_interface::ChainableControllerInterface
{
public:
    RMConnectingRodGripperController();
    ~RMConnectingRodGripperController() override = default;

    controller_interface::CallbackReturn on_init() override;
    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;
    std::vector<hardware_interface::StateInterface> on_export_state_interfaces() override;

    controller_interface::return_type update_and_write_commands(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;
    controller_interface::return_type update_reference_from_subscribers(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;
    bool on_set_chained_mode(bool chained_mode) override;

private:
    using GripperState = rm_connecting_rod_gripper_controller::GripperState;
    using PidConfig = rm_connecting_rod_gripper_controller::PidConfig;
    using PidDebugData = rm_connecting_rod_gripper_controller::PidDebugData;

    template<typename MsgT>
    using RtPublisher = realtime_tools::RealtimePublisher<MsgT>;

    struct DebugPublishers
    {
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> target_position;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> command_effort;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> motor_position;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> motor_velocity;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> motor_effort;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> left_joint_position;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> left_joint_velocity;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> right_joint_position;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> right_joint_velocity;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_kp;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_ki;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_kd;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_max_output;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_max_integral;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_static_friction;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_error;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_p_term;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_i_term;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_d_term;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_friction_term;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_output;
        std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> pid_integral_error;
    };

    static constexpr int READ_MOTOR_POSITION_INDEX = 0;
    static constexpr int READ_MOTOR_VELOCITY_INDEX = 1;
    static constexpr int READ_MOTOR_EFFORT_INDEX = 2;
    static constexpr int WRITE_MOTOR_EFFORT_INDEX = 0;

    std::shared_ptr<::rm_connecting_rod_gripper_controller::ParamListener> param_listener_;
    ::rm_connecting_rod_gripper_controller::Params params_;
    std::unique_ptr<rm_connecting_rod_gripper_controller::ConnectingRodGripperCore> core_;

    std::atomic<double> kp_{0.0};
    std::atomic<double> ki_{0.0};
    std::atomic<double> kd_{0.0};
    std::atomic<double> max_output_{0.0};
    std::atomic<double> max_integral_{0.0};
    std::atomic<double> static_friction_{0.0};
    std::atomic<double> deadband_{0.0};

    double motor_position_ = 0.0;
    double motor_velocity_ = 0.0;
    double motor_effort_ = 0.0;
    double left_joint_position_ = 0.0;
    double left_joint_velocity_ = 0.0;
    double right_joint_position_ = 0.0;
    double right_joint_velocity_ = 0.0;
    double target_position_ = 0.0;
    double command_effort_ = 0.0;
    PidDebugData pid_debug_{};

    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> open_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> close_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> toggle_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> kp_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> ki_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> kd_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> max_output_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> max_integral_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> static_friction_sub_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> deadband_sub_;

    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr state_raw_publisher_;
    std::shared_ptr<RtPublisher<std_msgs::msg::Int8>> state_publisher_;
    DebugPublishers debug_publishers_{};

    void open_callback_(const std_msgs::msg::Bool::ConstSharedPtr msg);
    void close_callback_(const std_msgs::msg::Bool::ConstSharedPtr msg);
    void toggle_callback(const std_msgs::msg::Bool::ConstSharedPtr msg);
    void kp_callback_(const std_msgs::msg::Float32::ConstSharedPtr msg);
    void ki_callback_(const std_msgs::msg::Float32::ConstSharedPtr msg);
    void kd_callback_(const std_msgs::msg::Float32::ConstSharedPtr msg);
    void max_output_callback_(const std_msgs::msg::Float32::ConstSharedPtr msg);
    void max_integral_callback_(const std_msgs::msg::Float32::ConstSharedPtr msg);
    void static_friction_callback_(const std_msgs::msg::Float32::ConstSharedPtr msg);
    void deadband_callback_(const std_msgs::msg::Float32::ConstSharedPtr msg);

    bool read_motor_state_();
    void update_virtual_state_();
    PidConfig current_pid_config_() const;
    void publish_state_();
    void publish_debug_();
    void reset_debug_publishers_();
    std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> create_debug_publisher_(
        const std::string & suffix);
    static void publish_float_(
        const std::shared_ptr<RtPublisher<std_msgs::msg::Float32>> & publisher,
        double value);
};

}  // namespace RM_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    RM_hardware_interface::RMConnectingRodGripperController,
    controller_interface::ChainableControllerInterface)

#endif  // RM_CONNECTING_ROD_GRIPPER_CONTROLLER__RM_CONNECTING_ROD_GRIPPER_CONTROLLER_HPP_
