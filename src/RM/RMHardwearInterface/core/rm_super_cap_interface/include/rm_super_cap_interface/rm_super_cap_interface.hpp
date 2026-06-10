#ifndef RM_SUPER_CAP_INTERFACE_RM_SUPER_CAP_INTERFACE_HPP_
#define RM_SUPER_CAP_INTERFACE_RM_SUPER_CAP_INTERFACE_HPP_

#include "rm_candevice_hardware_interface/can_device_interface.hpp"

#include "realtime_tools/realtime_publisher.hpp"

#include "std_msgs/msg/float32.hpp"

#include <vector>

// 读取can帧数据结构
struct SuperCapFdbStruct
{
    uint8_t cap_state_fdb;
    uint8_t cap_voltage_x5;
    int16_t input_power_x100;
    int16_t cap_power_x100; 
    uint16_t battery_consumption;

}__attribute__((packed));

// 发送can帧数据结构
struct SuperCapSetStruct
{
    uint8_t cap_state_set;
    uint8_t fly_extra_set;
	float power_limit_set;
    // seem no use
    uint8_t raw_power_limit; 
    uint8_t battery_consumption;
}__attribute__((packed));

namespace RM_hardware_interface{

class RMSuperCap : public CANDeviceInterface{

public:
    RMSuperCap() = default;
    ~RMSuperCap() = default;

    CanProcessResult read(const struct can_frame& frame) override;
    hardware_interface::return_type write(std::unordered_map<uint32_t, struct can_frame>& frames) override;
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
    CallbackReturn get_target_receive_headers(std::vector<uint16_t>& headers) override;

    DeviceState get_device_state() const override;

    CallbackReturn enable() override;
    CallbackReturn disable() override;
    CallbackReturn zero() override;

    std::vector<can_frame> get_disable_frames() override;

    virtual CallbackReturn on_init( const hardware_interface::ComponentInfo& info) override;
    virtual CallbackReturn on_configure(std::vector<can_frame>& init_frames) override;
    virtual CallbackReturn on_activate(std::vector<can_frame>& enable_frames) override;
    virtual CallbackReturn on_deactivate(std::vector<can_frame>& disable_frames) override;
    virtual CallbackReturn on_cleanup(std::vector<can_frame>& cleanup_frames) override;
    virtual CallbackReturn on_shutdown(std::vector<can_frame>& shutdown_frames) override;

protected:

    // 读取canid
    uint16_t can_id = 0x000;
    // 发送canid
    uint16_t send_can_id = 0x000;
    // debug
    bool debug_ = false;

    double power_limit_ = 50.0;


    const int STATE_CAP_STATE = 0;
    const std::string STATE_CAP_STATE_NAME = "cap_state";
    const int STATE_CAP_VOLTAGE = 1;
    const std::string STATE_CAP_VOLTAGE_NAME = "cap_voltage";
    const int STATE_INPUT_POWER = 2;
    const std::string STATE_INPUT_POWER_NAME = "input_power";
    const int STATE_CAP_POWER = 3;
    const std::string STATE_CAP_POWER_NAME = "cap_power";

    std::vector<double> export_state_buffer_ = {0.0, 0.0, 0.0, 0.0};

    const int COMMAND_FLY_EXTRA = 0;
    const std::string COMMAND_FLY_EXTRA_NAME = "fly_extra";
    const int COMMAND_BATTERY_CONSUMPTION = 1;
    const std::string COMMAND_BATTERY_CONSUMPTION_NAME = "battery_consumption";

    std::vector<double> export_command_buffer_ = {0.0, 0.0};

    // debug part
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> state_cap_state_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> state_cap_voltage_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> state_input_power_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> state_cap_power_pub_ = nullptr;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> command_fly_extra_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> command_battery_consumption_pub_ = nullptr;

    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> read_loop_time_pub_ = nullptr;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> write_loop_time_pub_ = nullptr;


}; // class RMSuperCap


} // namespace RM_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RMSuperCap, RM_hardware_interface::CANDeviceInterface);

#endif // RM_SUPER_CAP_INTERFACE_RM_SUPER_CAP_INTERFACE_HPP_
