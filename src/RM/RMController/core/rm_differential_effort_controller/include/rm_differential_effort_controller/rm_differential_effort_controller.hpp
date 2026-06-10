#ifndef RM_DIFFERENTIAL_EFFORT_CONTROLLER_HPP_
#define RM_DIFFERENTIAL_EFFORT_CONTROLLER_HPP_

#include <chrono>
#include <cmath>
#include <atomic>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>
#include <mutex>

#include "controller_interface/chainable_controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int8.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "rm_controller_interface/msg/end_differential_effort_command.hpp"

#include "rm_differential_effort_controller/rm_differential_effort_controller_parameters.hpp"
#include "rm_differential_effort_controller/circle_counter.hpp"

#include "rm_watch_dog/rm_watch_dog.hpp"


namespace RM_hardware_interface{

// 标零状态
enum class ZERO_STATE{
    ZERO_FAIL = -1,
    ZERO_INPROGRESS = 0,
    ZERO_FORCE = 2,
    ZERO_OK = 1,
    INTERNAL_READ_ERROR = 3,
};

class RMDifferentialEffortController : public controller_interface::ChainableControllerInterface{
public:

    RMDifferentialEffortController();
    ~RMDifferentialEffortController()=default;


    controller_interface::CallbackReturn on_init() override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::return_type update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    std::vector<hardware_interface::StateInterface> on_export_state_interfaces() override;

    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    bool on_set_chained_mode(bool chained_mode) override;

private:

    // parameters
    std::shared_ptr<rm_differential_effort_controller::ParamListener> param_listener_;
    rm_differential_effort_controller::Params params_;

    std::shared_ptr<CircleCounter> motor_left_circle_counter_=nullptr;
    std::shared_ptr<CircleCounter> motor_right_circle_counter_=nullptr;

    bool chainable_=false;

    // r_2/r_1
    double gear_ratio_;

    // inverse

    bool inverse_pitch_;
    bool inverse_roll_;

    // torque_transfer_coefficient
    double pitch_joint_torque_transfer_coefficient_;
    double roll_joint_torque_transfer_coefficient_;

    // zero part

    // 到达限位的次数
    int zero_reach_limit_attempts_ = 0;

    //当前置零状态
    std::atomic<ZERO_STATE> zero_state_{ZERO_STATE::ZERO_FAIL};

    //置零使用的effort
    double zero_left_effort_=0.0;
    double zero_right_effort_=0.0;

    // 置零后pitch位置
    double zero_pitch_position_=0.0;
    // 置零后roll位置
    double zero_roll_position_=0.0;

    //前一次置零过程中的位置
    double previous_zero_motor_left_position_=0.0;
    double previous_zero_motor_right_position_=0.0;

    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> zero_sub_;
    void zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> force_zero_sub_;
    void force_zero_sub_callback_(const std_msgs::msg::Bool::SharedPtr msg);

    std::mutex zero_start_time_mutex_;
    rclcpp::Time zero_start_time_;

    // zero状态发布者
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Int8>> zero_state_pub_ = nullptr;

    // command part

    std::shared_ptr<rclcpp::Subscription<rm_controller_interface::msg::EndDifferentialEffortCommand>> command_sub_;
    void command_sub_callback_(const rm_controller_interface::msg::EndDifferentialEffortCommand::SharedPtr msg);

    //数据交换缓冲区
    realtime_tools::RealtimeBuffer<rm_controller_interface::msg::EndDifferentialEffortCommand> command_buffer_;
    std::atomic<bool> command_received_{false};
    std::atomic<bool> wait_for_fresh_command_after_zero_{false};
    std::shared_ptr<RM_hardware_interface::Watchdog> watchdog_;

    // debug_mode
    bool debug_mode_=false;

    // motor state / motor command

    double motor_left_state_position_=0.0;
    double motor_left_state_velocity_=0.0;
    double motor_left_state_effort_=0.0;
    double motor_right_state_position_=0.0;
    double motor_right_state_velocity_=0.0;
    double motor_right_state_effort_=0.0;
    double motor_left_command_effort_=0.0;
    double motor_right_command_effort_=0.0;
    double motor_left_state_expand_position_=0.0;
    double motor_right_state_expand_position_=0.0;

    double pitch_state_position_=0.0;
    double pitch_state_velocity_=0.0;
    double pitch_state_effort_=0.0;
    double roll_state_position_=0.0;
    double roll_state_velocity_=0.0;
    double roll_state_effort_=0.0;
    double pitch_command_effort_=0.0;
    double roll_command_effort_=0.0;
    double max_motor_effort_command_=0.0;

    /**
     * 
     * @brief 读取电机的状态信息到本地变量中
     * @brief 在读取完所有的信息之后，从电机的状态信息中更新pitch和roll的状态信息，并且从command信息中更新电机的command信息
     * @brief 会更新state的export的信息，但是不会写入command的write信息
     * @return true 读取成功 false 有optional接口没有连接成功
     * 
     */
    bool update_motor_states_();

    // ref/state index

    const int EXPORT_PITCH_COMMAND_EFFORT_INDEX_=0;
    const int EXPORT_ROLL_COMMAND_EFFORT_INDEX_=1;

    const int EXPORT_PITCH_STATE_POSITION_INDEX_=0;
    const int EXPORT_PITCH_STATE_VELOCITY_INDEX_=1;
    const int EXPORT_PITCH_STATE_EFFORT_INDEX_=2;
    const int EXPORT_ROLL_STATE_POSITION_INDEX_=3;
    const int EXPORT_ROLL_STATE_VELOCITY_INDEX_=4;
    const int EXPORT_ROLL_STATE_EFFORT_INDEX_=5;

    const int READ_MOTOR_LEFT_POSITION_INDEX_=0;
    const int READ_MOTOR_LEFT_VELOCITY_INDEX_=1;
    const int READ_MOTOR_LEFT_EFFORT_INDEX_=2;
    const int READ_MOTOR_RIGHT_POSITION_INDEX_=3;
    const int READ_MOTOR_RIGHT_VELOCITY_INDEX_=4;
    const int READ_MOTOR_RIGHT_EFFORT_INDEX_=5;

    const int WRITE_MOTOR_LEFT_EFFORT_INDEX_=0;
    const int WRITE_MOTOR_RIGHT_EFFORT_INDEX_=1;

    // state process functions

    controller_interface::return_type process_zero_(const rclcpp::Time & time, const rclcpp::Duration & period);
    controller_interface::return_type process_command_(const rclcpp::Time & time, const rclcpp::Duration & period);
    controller_interface::return_type process_zero_failure_(const rclcpp::Time & time, const rclcpp::Duration & period);
    controller_interface::return_type process_force_zero_(const rclcpp::Time & time, const rclcpp::Duration & period);
    controller_interface::return_type process_internal_read_error_(const rclcpp::Time & time, const rclcpp::Duration & period);

    // publishers

    // time_loop publisher
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_time_loop_pub_ = nullptr;
    // callinterval publisher
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_callinterval_pub_ = nullptr;
    // end differential state publisher
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_state_position_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_state_velocity_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_state_effort_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_state_position_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_state_velocity_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_state_effort_pub_ = nullptr;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_roll_command_effort_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_pitch_command_effort_pub_ = nullptr;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_left_state_position_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_left_state_velocity_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_left_state_effort_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_right_state_position_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_right_state_velocity_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_right_state_effort_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_left_state_expand_position_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_right_state_expand_position_pub_ = nullptr;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_left_command_effort_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_motor_right_command_effort_pub_ = nullptr;

    void publish_debug_info_();

    // Hold commands to zero until a fresh command arrives after zeroing.
    void enter_post_zero_hold_();
    void apply_motor_command_saturation_();



}; // class RMDifferentialEffortController



} // namespace RM_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RMDifferentialEffortController, controller_interface::ChainableControllerInterface);

#endif // RM_DIFFERENTIAL_EFFORT_CONTROLLER_HPP_
