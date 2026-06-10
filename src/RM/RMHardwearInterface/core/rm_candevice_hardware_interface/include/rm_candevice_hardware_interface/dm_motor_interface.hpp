#ifndef DM_MOTOR_INTERFACE_HPP__
#define DM_MOTOR_INTERFACE_HPP__

#include "rm_candevice_hardware_interface/can_device_interface.hpp"

#include "turncounter/turncounter.hpp"
// #include "synchronousbelt/synchronousbelt.hpp"
#include "turncounter/turncounter.hpp"

#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float32.hpp>


namespace RM_hardware_interface{

class DMMotor : public CANDeviceInterface{

public:
    DMMotor() = default;
    ~DMMotor() = default;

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

    // reverse
    bool reverse_ = false;

    // send_peer_times 每多少次调用发送一次can帧
    int send_peer_times_ = 1;
    int send_count_ = 0;

private:

    enum class ControlModel {
        MIT = 0, // MIT模式
        EFFORT = 4, // 力矩模式
        POSITION = 1, // 位置模式
        VELOCITY = 2, // 速度模式
        ERROR = 3, // 错误
    };

    size_t expected_state_interface_count_() const {
        return 6;
    }

    size_t expected_command_interface_count_() const {
        switch (control_model_){
        case ControlModel::MIT:
            return 5;
        case ControlModel::POSITION:
            return 2;
        case ControlModel::VELOCITY:
        case ControlModel::EFFORT:
            return 1;
        default:
            return 0;
        }
    }

    static std::string control_model_to_string_(ControlModel model) {
        switch (model) {
            case ControlModel::MIT:
                return "MIT";
            case ControlModel::EFFORT:
                return "EFFORT";
            case ControlModel::POSITION:
                return "POSITION";
            case ControlModel::VELOCITY:
                return "VELOCITY";
            case ControlModel::ERROR:
                return "ERROR";
            default:
                return "UNKNOWN_CONTROL_MODEL";
        }
    }

    static ControlModel str_to_control_model_(const std::string& control_model_str){
        if(control_model_str == "MIT"){
            return ControlModel::MIT;
        }
        else if(control_model_str == "P" || control_model_str == "position"){
            return ControlModel::POSITION;
        }
        else if(control_model_str == "V" || control_model_str == "velocity"){
            return ControlModel::VELOCITY;
        }
        else if(control_model_str == "E" || control_model_str == "effort"){
            return ControlModel::EFFORT;
        }
        else{
            return ControlModel::ERROR;
        }
    }


    enum class CANFrameProcessorError : std::uint8_t{
        ERR_DISABLE = 0,         ///< 电机失能
        OK_ENABLE = 1,          ///< 电机使能
        ERR_OVERVOLTAGE = 8,     ///< 电机过压
        ERR_UNDERVOLTAGE = 9,    ///< 电机欠压
        ERR_OVERCURRENT = 0xA,   ///< 电机过电流
        ERR_MOS_OVERTEMP = 0xB,  ///< M驱动上 MOS 过温
        ERR_COIL_OVERTEMP = 0xC, ///< 电机线圈过温
        ERR_COMM_LOST = 0xD,     ///< 通讯丢失
        ERR_OVERLOAD = 0xE,      ///< 过载
        ERR_CANID = 0xF,          ///< CAN ID 错误，也就是说处理的CAN帧不是发给这个电机的
    };

    static std::string can_frame_processor_error_to_string_(CANFrameProcessorError error) {
        switch (error) {
            case CANFrameProcessorError::ERR_DISABLE:
                return "ERR_DISABLE";
            case CANFrameProcessorError::OK_ENABLE:
                return "OK_ENABLE";
            case CANFrameProcessorError::ERR_OVERVOLTAGE:
                return "ERR_OVERVOLTAGE";
            case CANFrameProcessorError::ERR_UNDERVOLTAGE:
                return "ERR_UNDERVOLTAGE";
            case CANFrameProcessorError::ERR_OVERCURRENT:
                return "ERR_OVERCURRENT";
            case CANFrameProcessorError::ERR_MOS_OVERTEMP:
                return "ERR_MOS_OVERTEMP";
            case CANFrameProcessorError::ERR_COIL_OVERTEMP:
                return "ERR_COIL_OVERTEMP";
            case CANFrameProcessorError::ERR_COMM_LOST:
                return "ERR_COMM_LOST";
            case CANFrameProcessorError::ERR_OVERLOAD:
                return "ERR_OVERLOAD";
            case CANFrameProcessorError::ERR_CANID:
                return "ERR_CANID";
            default:
                return "UNKNOWN_ERROR";
        }
    }

    // 用于MIT控制模式的控制帧数据结构体
    struct MITControlFrameData{
        uint16_t position_des : 16;  ///< 期望位置
        uint16_t velocity_des : 12; ///< 期望速度
        uint16_t kp : 12;
        uint16_t kd : 12;
        uint16_t torque_ff : 12;
    }__attribute__((packed));

    /**
     * @brief 电机反馈数据结构体
     * 
     */
    struct MotorFeedBackTypeDef{
        uint8_t ID : 4;            ///< 电机反馈ID
        CANFrameProcessorError ERR : 4; ///< 电机状态码, 0：失能，1：使能，8：超压，9欠压，A：过电流，B：MOS过温，C：电机线圈过温，D：通讯丢失，E：过载
        uint16_t PositionFdb : 16;     ///< 电机当前位置反馈
        uint16_t SpeedFdb : 12;        ///< 电机当前速度反馈
        uint16_t TorqueFdb : 12;       ///< 电机当前扭矩反馈
        uint16_t TemMOS : 8;          ///< M驱动上 MOS 的平均温度，单位℃
        uint16_t TemRotor : 8;        ///< 表示电机内部线圈的平均温度，单位℃
    }__attribute__((packed));

    struct MotorLimitTypeDef{
        float MaxPosition;     ///< 最大位置，单位弧度
        float MinPosition;     ///< 最小位置，单位弧度
        float MaxVelocity;     ///< 最大速度，单位弧度每秒
        float MinVelocity;     ///< 最小速度，单位弧度每秒
        float MaxTorque;       ///< 最大扭矩，单位牛米
        float MinTorque;       ///< 最小扭矩，单位牛米
        float MaxKp;           ///< 最大位置环比例增益
        float MaxKd;           ///< 最大速度环比例增益
    };

private:

    // 电机can id
    uint8_t can_id_;

    // 电机master id 反馈用
    uint32_t master_id_;

    // command can id
    uint32_t command_id_;

    /**
     * @brief 电机参数限制，主要用于值映射
     * 
     */
    MotorLimitTypeDef limits_ = {};

    // 电机控制模式
    ControlModel control_model_ = ControlModel::ERROR;

    // 同步带
    std::shared_ptr<RM_TurnCounter::TurnCounter> turncounter_ptr_ = nullptr;

    // turncounter_rate_
    double turncounter_rate_ = 1.0;

    // error_occurred_ 标志位，表示电机是否出现错误
    bool error_occurred_ = false;

    double synchronousbelt_efficiency_ = 1.0;

    // 速度反馈低通滤波
    double vel_lpf_alpha_ = 0.0; // (0,1] 启用；<=0 关闭
    double vel_lpf_state_ = 0.0;
    bool vel_lpf_inited_ = false;

    // 安全温度阈值
    double max_motor_temperature_ = 80.0; // 电机线圈最高温度
    double max_mos_temperature_ = 80.0;   // MOS最高温度
    // over_temperature_ 标志位，表示电机是否过温
    bool over_temperature_ = false;

    const uint8_t Enable_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};           // 使能帧，DM电机需要初始化时发送该帧才能控制
    const uint8_t Disable_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};          // 失能帧
    const uint8_t SaveZeroPosition_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE}; // 保存零点帧
    const uint8_t ClearError_Frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};       // 清除错误帧


    can_frame enable_frame_ = {};
    can_frame disable_frame_ = {};
    can_frame save_zero_position_frame_ = {};
    can_frame clear_error_frame_ = {};

    const int STATE_POSITION_INDEX = 0;
    const int STATE_VELOCITY_INDEX = 1;
    const int STATE_EFFORT_INDEX = 2;
    const int STATE_TEMPERATURE_INDEX = 3;
    const int STATE_TEMPERATURE_ROTOR_INDEX = 4;
    const int STATE_ERROR_INDEX = 5;

    const int COMMAND_MIT_POSITION_INDEX = 0;
    const int COMMAND_MIT_VELOCITY_INDEX = 1;
    const int COMMAND_MIT_KP_INDEX = 2;
    const int COMMAND_MIT_KD_INDEX = 3;
    const int COMMAND_MIT_TORQUE_INDEX = 4;

    const int COMMAND_PV_POSITION_INDEX = 0;
    const int COMMAND_PV_VELOCITY_INDEX = 1;

    const int COMMAND_V_VELOCITY_INDEX = 0;

    const int COMMAND_E_EFFORT_INDEX = 0;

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
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::DMMotor, RM_hardware_interface::CANDeviceInterface);


#endif // DM_MOTOR_INTERFACE_HPP__
