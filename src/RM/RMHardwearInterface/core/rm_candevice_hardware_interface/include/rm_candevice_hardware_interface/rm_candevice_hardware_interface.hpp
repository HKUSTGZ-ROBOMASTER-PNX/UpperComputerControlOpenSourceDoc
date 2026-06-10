#ifndef RM_CAN_DEVICE_HARDWARE_INTERFACE_HPP
#define RM_CAN_DEVICE_HARDWARE_INTERFACE_HPP

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "candriver/candriver.hpp"
#include "rm_candevice_hardware_interface/can_device_interface.hpp"
#include <pluginlib/class_loader.hpp>

#include <atomic>
#include <mutex>
#include <realtime_tools/realtime_publisher.hpp>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/int32.hpp"
#include "rm_hardware_interface/msg/raw_can.hpp"
#include "rm_hardware_interface/msg/motor_state.hpp"
#include "rm_hardware_interface/msg/motor_command.hpp"

#include <unordered_map>
#include <vector>

namespace RM_hardware_interface{

using realtime_tools::RealtimePublisher;
using StateInterface = hardware_interface::StateInterface;
using HardwareInfo = hardware_interface::HardwareInfo;
using CallbackReturn = hardware_interface::CallbackReturn;
using CommandInterface = hardware_interface::CommandInterface;
using return_type = hardware_interface::return_type;
using candriver = RM_communication::CanDriver;
using CanIOResult = RM_communication::CanIOResult;

// 包内置支持的CAN设备插件映射
const std::unordered_map<std::string, std::string> PACKAGE_SUPPORTED_CAN_DEVICE_MAP = {
    {"DM", "RM_hardware_interface/DMMotor"},
    {"DJI", "RM_hardware_interface/DJIMotor"}
};

class RM_CanDeviceHardwareInterface : public hardware_interface::SystemInterface{

enum class CanReadMode{
    // 只读取最新的不同的帧
    READ_UNIQUIE,
    // 读取所有的帧，包括重复帧
    READ_ALL,
};

public:
    RM_CanDeviceHardwareInterface() = default;
    ~RM_CanDeviceHardwareInterface();

    CallbackReturn on_init(const HardwareInfo & hardware_info) override;

    std::vector<StateInterface> export_state_interfaces() override;

    std::vector<CommandInterface> export_command_interfaces() override;

    return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state);
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state);
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state);

    CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state);
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state);
    CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state);

private:

    // Keep plugin loader alive longer than plugin instances in devices_.
    std::unique_ptr<pluginlib::ClassLoader<CANDeviceInterface>> can_device_loader_ = nullptr;

    // Serialize non-realtime callbacks with lifecycle teardown paths.
    std::mutex callback_mutex_;

    // 每个device的MotorBase派生类
    std::vector<std::shared_ptr<CANDeviceInterface>> devices_;

    // 每个 devices de config
    std::vector<ComponentInfo> device_configs_;

    // CanDriver
    std::shared_ptr<candriver> can_driver_=nullptr;

    // Canport
    std::string can_port_ = "can0";

    // device enable pub
    std::vector<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>::SharedPtr> device_enable_pubs_;

    // 监控每个设备的can反馈帧丢失情况
    std::vector<int> device_read_lost_counts_;

    // 订阅设备position归零的topic，这个时不可持续的，如果不持续发送true，设备不会归零
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr zero_position_sub_ = nullptr;

    // 订阅设备是否使能的topic，这个时状态持续的，发送true则使能，发送false则失能
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_device_sub_ = nullptr;

    // enable_device_sub_ topic
    std::string enable_device_topic_ = "enable";
    // zero_position_sub_ topic
    std::string zero_position_topic_ = "zero";

    // error && cleanup config

    // 失能设备时发送失能帧的次数，增加这个参数是因为有些设备在失能时可能会丢帧，所以可以发送多次失能帧来增加成功率
    size_t disable_send_times_ = 5;

    // 每次发送失能帧之间的时间间隔，单位毫秒
    int disable_send_interval_ms_ = 1;

    void zero_position_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void enable_device_callback(const std_msgs::msg::Bool::SharedPtr msg);

    /**
     * @brief 强制失能所有设备，一般在控制器退出的时候进行调用
     * 
     */
    void force_disable_all_device();

    /**
     * @brief 发送can并且检查是否正常发送
     * 
     * @param frame 
     */
    void send_can_frame(const struct can_frame& frame);

    /**
     * @brief 混合通用配置和设备专用配置，设备专用配置优先级更高，将 general_config 中的键值对
     * 添加到 specific_config 中，除非 specific_config 已经包含该键
     */
    void mix_config(const std::unordered_map<std::string, std::string>& general_config, std::unordered_map<std::string, std::string>& specific_config);

    // Whether realtime debug publishers are enabled.
    bool debug_ = false;

    // Last cycle timestamps used to publish loop interval metrics.
    rclcpp::Time last_read_time_;
    rclcpp::Time last_write_time_;

    // Configured CAN receive policy: keep all frames or keep latest per CAN ID.
    CanReadMode can_read_mode_ = CanReadMode::READ_UNIQUIE;

    // Realtime debug publishers for interval/raw-frame/elapsed-time metrics.
    realtime_tools::RealtimePublisher<std_msgs::msg::Float32>::SharedPtr write_time_interval_publishers_ = nullptr;
    realtime_tools::RealtimePublisher<std_msgs::msg::Float32>::SharedPtr read_time_interval_publishers_ = nullptr;
    realtime_tools::RealtimePublisher<rm_hardware_interface::msg::RawCan>::SharedPtr read_can_frame_publisher_ = nullptr;
    realtime_tools::RealtimePublisher<rm_hardware_interface::msg::RawCan>::SharedPtr write_can_frame_publisher_ = nullptr;

    realtime_tools::RealtimePublisher<std_msgs::msg::Float32>::SharedPtr read_time_use_publishers_ = nullptr;
    realtime_tools::RealtimePublisher<std_msgs::msg::Float32>::SharedPtr write_time_use_publishers_ = nullptr;

    // Reused containers to avoid per-cycle heap allocations.
    std::vector<can_frame> read_frames_;
    std::unordered_map<uint32_t, struct can_frame> write_frames_to_send_;

    // Per-device receive-header filters and the derived dispatch cache.
    std::vector<std::vector<uint16_t>> device_target_receive_headers_;
    std::unordered_map<uint16_t, std::vector<size_t>> header_device_dispatch_map_;
    std::vector<size_t> device_indices_accept_all_frames_;

    // Marks whether a device received at least one target frame in the current cycle.
    std::vector<bool> device_received_target_frame_in_cycle_;

    // Helpers for parsing header filters and handling CAN I/O results.
    CallbackReturn parse_target_receive_headers_param(
        const std::unordered_map<std::string, std::string>& parameters,
        std::vector<uint16_t>& headers,
        const std::string& device_name
    );
    void rebuild_receive_dispatch_cache();
    void handle_can_send_result(
        CanIOResult send_result,
        const struct can_frame& frame,
        const char* context
    );
    static uint32_t normalize_can_header(canid_t can_id);
};

} // namespace RM_hardware_interface

#endif // RM_CAN_DEVICE_HARDWARE_INTERFACE_HPP
