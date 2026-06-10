#ifndef MIT_TEST_CONTROLLER__MIT_TEST_CONTROLLER_HPP_
#define MIT_TEST_CONTROLLER__MIT_TEST_CONTROLLER_HPP_

#include <chrono>
#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "mit_test_controller/mit_test_controller_parameters.hpp"

#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/geometry.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/collision/broadphase.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/parsers/srdf.hpp"

#include "rm_controller_interface/msg/position_speed_command.hpp"

#include "rm_watch_dog/rm_watch_dog.hpp"

// #define DEBUG

namespace RM_hardware_interface{

class RMMitTestController : public controller_interface::ChainableControllerInterface{

public:
    RMMitTestController();

    controller_interface::CallbackReturn on_init() override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::return_type update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    bool on_set_chained_mode(bool chained_mode) override;

private:

    std::mutex model_mtx_;
    std::unique_ptr<pinocchio::Model> model_=nullptr;

    std::shared_ptr<mit_test_controller::ParamListener> param_listener_=nullptr;

    mit_test_controller::Params params_;

    // param

    std::atomic<float> kp{0.0};
    std::atomic<float> kd{0.0};
    double dead_band_ = 0.0;
    std::string robot_description_topic_;

    // 是否启用链式控制
    bool chainable_=false;

    double time_out_ = 0.1;

    // 看门狗
    std::unique_ptr<RM_hardware_interface::Watchdog> watchdog_=nullptr;

    // robot data
    std::unique_ptr<pinocchio::Data> data_=nullptr;

    #ifdef DEBUG

    realtime_tools::RealtimePublisher<std_msgs::msg::Float32>::SharedPtr debug_time_interval_publisher_=nullptr;
    // 上一次接收到命令的时间，也就是调用 update_and_write_commands 的时间
    rclcpp::Time last_time_ = rclcpp::Time(0,0);

    #endif

    // index setup

    const int EXPORTED_COMMAND_POSITION_INDEX=0;
    const int EXPORTED_COMMAND_VELOCITY_INDEX=1;

    const int READ_STATE_VELOCITY_INDEX=0;
    const int READ_STATE_POSITION_INDEX=1;
    const int READ_STATE_EFFORT_INDEX=2;

    const int WRITE_COMMAND_EFFORT_INDEX=0;


    // sub
    std::shared_ptr<rclcpp::Subscription<rm_controller_interface::msg::PositionSpeedCommand>> command_subscriber_=nullptr;
    realtime_tools::RealtimeBuffer<rm_controller_interface::msg::PositionSpeedCommand::SharedPtr> command_buffer_;
    void _command_callback(const rm_controller_interface::msg::PositionSpeedCommand::SharedPtr msg){
        command_buffer_.writeFromNonRT(msg);
        watchdog_->reset();
    }

    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> kp_subscriber_=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> kd_subscriber_=nullptr;
    void _kp_callback(const std_msgs::msg::Float32::SharedPtr msg){
        kp.store(msg->data);
    }
    void _kd_callback(const std_msgs::msg::Float32::SharedPtr msg){
        kd.store(msg->data);
    }

    // sub for robotdiscriptor
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::String>> robot_description_subscriber_=nullptr;
    void _robot_description_callback(const std_msgs::msg::String::SharedPtr msg){
        std::string urdf_string = msg->data;
        std::lock_guard<std::mutex> lock(model_mtx_);
        model_ = std::make_unique<pinocchio::Model>();
        pinocchio::urdf::buildModelFromXML(urdf_string, *model_);
        data_ = std::make_unique<pinocchio::Data>(*model_);
        RCLCPP_INFO(get_node()->get_logger(),"Robot description updated, model has %u joints",model_->njoints);
    }

    // realtime pub for ref and state
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> position_state_publisher_=nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> velocity_state_publisher_=nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> effort_state_publisher_=nullptr;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> effort_reference_publisher_=nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> velocity_reference_publisher_=nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> position_reference_publisher_=nullptr;



}; // class RMMitTestController



}// namespace RM_hardware_interface


#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RMMitTestController, controller_interface::ChainableControllerInterface);

#endif // MIT_TEST_CONTROLLER__MIT_TEST_CONTROLLER_HPP_