#ifndef SPEED_EFFOR_CONTROLLER__SPEED_EFFOR_CONTROLLER_HPP_
#define SPEED_EFFOR_CONTROLLER__SPEED_EFFOR_CONTROLLER_HPP_

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "rm_speed_effor_controller/rm_speed_effor_controller_parameters.hpp"

#include "dynamic_pid_controller/dynamic_pid_controller.hpp"
#include "rm_watch_dog/rm_watch_dog.hpp"

// #define DEBUG

namespace RM_hardware_interface
{

template<typename T>
using RealtimePub = realtime_tools::RealtimePublisher<T>;

template<typename T>
using RealtimePubSharedPtr = typename realtime_tools::RealtimePublisher<T>::SharedPtr;

class RMSpeedEffortController : public controller_interface::ChainableControllerInterface{

public:
    RMSpeedEffortController();

    controller_interface::CallbackReturn on_init() override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::return_type update_and_write_commands(
        const rclcpp::Time & time,
        const rclcpp::Duration & period) override;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    controller_interface::return_type update_reference_from_subscribers(
        const rclcpp::Time & time,
        const rclcpp::Duration & period) override;

private:
    const int EFFORT_COMMAND_INDEX = 0;
    const int SPEED_STATE_INDEX = 0;
    const int EFFORT_STATE_INDEX = 1;

    // 参数获取
    std::shared_ptr<rm_speed_effor_controller::ParamListener> param_listener_ = nullptr;

    // 参数
    rm_speed_effor_controller::Params params_;

    // speed subscriber
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr speed_command_subscriber_ =
      nullptr;

    // 回调速度命令的缓冲区
    realtime_tools::RealtimeBuffer<std_msgs::msg::Float32MultiArray::ConstSharedPtr>
    speed_command_buffer_;

    void speed_command_callback(const std_msgs::msg::Float32MultiArray::ConstSharedPtr msg);

    // watch dog
    std::shared_ptr<Watchdog> watch_dog_ = nullptr;

    // motor struct，所有有关于当前电机的信息与控制量都放在这里面，包括PID控制器，参数，publisher，subscriber等
    struct MotorController
    {

        std::string joint_name;

        // pid controller
        std::shared_ptr<DynamicPIDController> pid_controller_ = nullptr;

        // 摩擦力补偿 t = k*v + b*sign(ref_v)
        std::atomic<double> friction_k_{0.0};
        std::atomic<double> friction_b_{0.0};

        // friction_k_ sub
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr friction_k_subscriber_ = nullptr;
        // friction_b_ sub
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr friction_b_subscriber_ = nullptr;

        // velocity state publisher
        RealtimePubSharedPtr<std_msgs::msg::Float32> velocity_state_publisher_ = nullptr;

        // raw velocity state publisher
        RealtimePubSharedPtr<std_msgs::msg::Float32> velocity_raw_state_publisher_ = nullptr;

        // effort state publisher
        RealtimePubSharedPtr<std_msgs::msg::Float32> effort_state_publisher_ = nullptr;

        // effort reference publisher
        RealtimePubSharedPtr<std_msgs::msg::Float32> effort_reference_publisher_ = nullptr;

        // velocity reference publisher
        RealtimePubSharedPtr<std_msgs::msg::Float32> velocity_reference_publisher_ = nullptr;

        // speed command subscriber for non-chainable mode
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_command_subscriber_ = nullptr;

        // command buffer for non-chainable mode
        realtime_tools::RealtimeBuffer<double> speed_command_buffer_;

        // watchdog timer
        std::shared_ptr<Watchdog> watch_dog_ = nullptr;

        // about realtime control
        double current_speed_ = 0.0;
        double raw_current_speed_ = 0.0;
        double filtered_current_speed_ = 0.0;
        double current_effort_ = 0.0;
        double speed_command_ = 0.0;
        double effort_command_ = 0.0;
        double velocity_state_cutoff_hz_ = 0.0;
        bool velocity_filter_initialized_ = false;

        // chainable control export interface
        std::shared_ptr<double> export_speed_command_chain_ = nullptr;

        // chainable
        bool chainable_ = false;

        // node
        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_ = nullptr;

        //debug_mode_ mode
        bool debug_mode_ = false;

        // 函数部分

        /**
         * @brief Construct a new Motor Controller object
         *
         * @param node
         * @param joint_name
         * @param commmand_topic
         * @param kp
         * @param ki
         * @param kd
         * @param max_output
         * @param integral_limit
         * @param dead_band
         * @param front_feed
         * @param integral_co_a
         * @param integral_co_b
         * @param friction_k
         * @param friction_b
         * @param derivative_only_on_measurement
         * @param time_out
         * @param chainable 如果为true则表示该电机使用级联控制模式，否则将会订阅话题获取速度命令
         * @param debug_mode 如果为true则表示开启debug模式，会发布各种状态话题，否则将不会创建publisher和subscriber
         */
        MotorController(
            std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
            const std::string & joint_name,
            const std::string & commmand_topic,
            const double & kp,
            const double & ki,
            const double & kd,
            const double & max_output,
            const double & integral_limit,
            const double & dead_band,
            const double & front_feed,
            const double & integral_co_a,
            const double & integral_co_b,
            const double & friction_k,
            const double & friction_b,
            const double & velocity_state_cutoff_hz,
            const bool & derivative_only_on_measurement,
            const double & time_out,
            bool chainable = false,
            bool debug_mode = false
        );

        /**
         * @brief 更新状态值，并且读取控制量，并且会计算出pid输出值
         *
         * @param current_speed
         * @param current_effort
         * @param external_speed_command 传入外部数据
         * @param period 当前控制周期
         */
        void update_state(
            const double & current_speed,
            const double & current_effort,
            const std::optional<double> & external_speed_command,
            const rclcpp::Duration & period);

        /**
         * @brief 获取pid输出值
         *
         * @return double pid 输出的力矩
         */
        double get_pid_output();

        /**
         * @brief 发布状态值，只有在debug模式下才会成功发布，否则直接轧钢
         *
         */
        void publish_state();

        /**
         * @brief 复位速度滤波器状态，下一次采样重新直通
         *
         */
        void reset_velocity_filter();

        /**
         * @brief 对速度状态进行低通滤波
         *
         * @param raw_speed 原始速度
         * @param period 当前控制周期
         * @return double 滤波后的速度
         */
        double filter_velocity_state(const double & raw_speed, const rclcpp::Duration & period);

    };

    // 所有电机控制器
    std::vector<std::shared_ptr<MotorController>> motor_controllers_;

    // 复用的外部命令缓冲，避免每周期分配
    std::vector<std::optional<double>> external_commands_;

    // debug
    bool debug_mode_ = false;

    // 调用间隔时间发布器
    realtime_tools::RealtimePublisher<std_msgs::msg::Float32>::SharedPtr
      debug_time_interval_publisher_ = nullptr;
    // 每次循环时间发布器
    realtime_tools::RealtimePublisher<std_msgs::msg::Float32>::SharedPtr debug_loop_time_publisher_
        =
      nullptr;

    // 上一次接收到命令的时间，也就是调用 update_and_write_commands 的时间
    rclcpp::Time last_time_ = rclcpp::Time(0, 0);

}; // class RMSpeedEffortController


}// namespace RM_hardware_interface


#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RMSpeedEffortController,
  controller_interface::ChainableControllerInterface);

#endif
