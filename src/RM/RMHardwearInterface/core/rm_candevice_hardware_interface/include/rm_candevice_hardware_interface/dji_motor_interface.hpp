#ifndef DJI_MOTOR_INTERFACE_HPP__
#define DJI_MOTOR_INTERFACE_HPP__

#include "rm_candevice_hardware_interface/can_device_interface.hpp"

#include "turncounter/turncounter.hpp"

#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float32.hpp>
namespace RM_hardware_interface{

class DJIMotor : public CANDeviceInterface{

public:
    DJIMotor() = default;
    ~DJIMotor() = default;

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

    // 电机是否使能
    std::atomic<bool> enabled_{false};

    // 外界enable指令，由 enableMotor 设置
    std::atomic<bool> external_enable_{false};

    // state接口
    std::vector<double> state_interfaces_;

    // command接口
    std::vector<double> command_interfaces_;

    // 置零标志
    std::atomic<bool> zero_flag_{false};
    std::atomic<bool> turn_counter_reset_requested_{false};

    // reverse
    bool reverse_ = false;

    // no_skip 标志
    bool no_skip_ = false;

    // send_peer_times 每多少次调用发送一次can帧
    int send_peer_times_ = 1;
    int send_count_ = 0;

private:

    enum  class DJI_MOTOR_TYPE{
        GM6020,
        C610,
        C620,
        OTHER
    };

    static DJI_MOTOR_TYPE string_to_dji_motor_type_(const std::string & type_str){

        if(type_str == "GM6020"){
            return DJI_MOTOR_TYPE::GM6020;
        }else if(type_str == "C610" || type_str == "M2006"){
            return DJI_MOTOR_TYPE::C610;
        }else if(type_str == "C620" || type_str == "M3508"){
            return DJI_MOTOR_TYPE::C620;
        }else{
            return DJI_MOTOR_TYPE::OTHER;
        }
    };

    DJI_MOTOR_TYPE dji_motor_type_ = DJI_MOTOR_TYPE::OTHER;

    // 电机反馈 can id
    uint32_t feedback_id_;

    // 电流反馈值编码器最大值
    uint32_t current_encoder_max_;

    // 电机can id
    uint8_t can_id_;

    // 电流反馈值最大值
    double current_max_;

    // 位置反馈值编码器最大值
    uint32_t position_encoder_max_;

    // 位置反馈值最大值，单位为 rad
    double position_max_;

    // 位置反馈值最小值，单位为 rad
    double position_min_;

    // 电机指令 can id
    uint32_t command_id_;

    // 电机指令 can 帧位置
    int command_frame_pose_;

    // 是否有温度反馈
    bool have_temperature_;

    // 电机过温阈值
    double max_motor_temperature_ = 80.0; 
    // 是否过温标志
    bool over_temperature_ = false; 

    // 是否反转力矩
    bool reverse_effort_ = false;
    
    // 减速比
    double gear_ratio_;

    // 转矩常数 减速比之后的
    double torque_constant_;

    // 转圈计数器
    std::shared_ptr<RM_TurnCounter::TurnCounter> turn_counter_;

    // offset
    double position_offset_ = 0.0;

    // 是否使用电流直接控制
    bool current_control_ = false;

    // 速度反馈低通滤波
    double vel_lpf_alpha_ = 0.0; // (0,1] 启用；<=0 关闭
    double vel_lpf_state_ = 0.0;
    bool vel_lpf_inited_ = false;

    const int COMMAND_EFFORT_OR_CURRENT_INDEX = 0;
    const int STATE_POSITION_INDEX = 0;
    const int STATE_VELOCITY_INDEX = 1;
    const int STATE_EFFORT_INDEX = 2;
    const int STATE_CURRENT_INDEX = 3;
    const int STATE_TEMPERATURE_INDEX = 4;

    std::unordered_map<std::string, std::string> params_;

// debug part
private:

    bool debug_enable_ = true;
    std::vector<std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> > debug_state_publishers_;
    std::vector<std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> > debug_ref_publishers_;
    std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>> debug_overtemp_publisher_;

    void init_debug_publishers_();
    void publish_debug_states_();
    void publish_debug_refs_();

};


} // namespace RM_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::DJIMotor, RM_hardware_interface::CANDeviceInterface);


#endif // DJI_MOTOR_INTERFACE_HPP__
