#ifndef RM_CAN_DEVICE_INTERFACE_HPP
#define RM_CAN_DEVICE_INTERFACE_HPP

#include "linux/can.h"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/logger.hpp"

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include <cstdint>
#include <chrono>
#include <string>
#include <memory>
#include <unordered_map>
#include <vector>


namespace RM_hardware_interface{

using ComponentInfo = hardware_interface::ComponentInfo;
using StateInterface = hardware_interface::StateInterface;
using HardwareInfo = hardware_interface::HardwareInfo;
using CallbackReturn = hardware_interface::CallbackReturn;
using CommandInterface = hardware_interface::CommandInterface;
using return_type = hardware_interface::return_type;

enum class DeviceState : uint8_t {
    ENABLED = 0,
    DISABLED = 1,
    ERROR = 2,
    UNINITIALIZED = 3
};

struct ErrorInfo {
    uint32_t code = 0;
    std::string category;
    std::string message;
    std::chrono::system_clock::time_point timestamp;
    bool recoverable = false;
};

enum class CanProcessResult : uint8_t {
    NOT_FOR_ME = 0,
    SUCCESS = 1,
    ERROR = 2
};

// ========== CAN 设备接口基类 ==========

class CANDeviceInterface {
public:
    CANDeviceInterface() = default;
    virtual ~CANDeviceInterface() = default;

    // ========== 生命周期管理 ==========
    
    /**
     * @brief 初始化设备（框架调用，用户实现 on_init）
     * @param node Hardware Interface 的 node（weak_ptr）
     * @param device_name 设备名称
     * @param info 设备配置信息
     * @return 初始化结果
     */
    CallbackReturn initialize(
        std::weak_ptr<rclcpp::Node> node,
        const std::string& device_name,
        const hardware_interface::ComponentInfo& info
    ){
        node_ = node;
        device_name_ = device_name;
        
        auto node_ptr = node.lock();
        if (!node_ptr) {
            std::cerr << "Failed to lock node weak_ptr during initialization of device '" 
                      << device_name << "'" << std::endl;
            return CallbackReturn::ERROR;
        }
        
        logger_ = std::make_shared<rclcpp::Logger>(node_ptr->get_logger().get_child(device_name_));

        clock_ = node_ptr->get_clock();

        RCLCPP_INFO(
            *logger_,
            "Initializing CAN device interface for device '%s'.",
            device_name.c_str()
        );

        return on_init(info);
    };
    
    /**
     * @brief 配置设备（框架调用）
     * @param init_frames 输出参数：需要发送的初始化帧
     * @return 配置结果
     */
    CallbackReturn configure(std::vector<can_frame>& init_frames){
        RCLCPP_INFO(
            *logger_,
            "Configuring CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_configure(init_frames);
    };
    
    /**
     * @brief 激活设备（框架调用）
     * @param enable_frames 输出参数：需要发送的使能帧
     * @return 激活结果
     */
    CallbackReturn activate(std::vector<can_frame>& enable_frames){
        RCLCPP_INFO(
            *logger_,
            "Activating CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_activate(enable_frames);
    };
    
    /**
     * @brief 失能设备（框架调用）
     * @param disable_frames 输出参数：需要发送的失能帧
     * @return 失能结果
     */
    CallbackReturn deactivate(std::vector<can_frame>& disable_frames){
        RCLCPP_INFO(
            *logger_,
            "Deactivating CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_deactivate(disable_frames);
    };
    
    /**
     * @brief 清理设备资源（框架调用）
     * @param cleanup_frames 输出参数：需要发送的清理帧
     * @return 清理结果
     */
    CallbackReturn cleanup(std::vector<can_frame>& cleanup_frames){
        RCLCPP_INFO(
            *logger_,
            "Cleaning up CAN device interface for device '%s'.",
            device_name_.c_str()
        );
        return on_cleanup(cleanup_frames);
    };

    /**
     * @brief 关闭设备接口（框架调用，默认实现）
     * @param shutdown_frames 输出参数：需要发送的关闭帧
     * @return 关闭结果
     */
    CallbackReturn shutdown(std::vector<can_frame>& shutdown_frames){
        if(logger_){
            RCLCPP_INFO(
                *logger_,
                "Shutting down CAN device interface for device '%s'.",
                device_name_.c_str()
            );
        }

        return on_shutdown(shutdown_frames);
    }
    
    // ========== CAN 通信 ==========
    
    /**
     * @brief 处理接收到的 CAN 帧
     * @param frame 接收到的 CAN 帧
     * @return CanProcessResult::NOT_FOR_ME - 该帧不属于此设备
     *         CanProcessResult::SUCCESS - 成功处理该帧
     *         CanProcessResult::ERROR - 处理该帧时发生错误
     */
    virtual CanProcessResult read(const struct can_frame& frame) = 0;
    
    /**
     * @brief 准备需要发送的 CAN 帧
     * @param frames 输出参数：帧容器（key=CAN_ID, value=frame），设备将待发送的帧添加到此映射中
     * @return hardware_interface::return_type::OK - 成功准备帧数据
     *         hardware_interface::return_type::ERROR - 准备过程中发生错误
     */
    virtual hardware_interface::return_type write(
        std::unordered_map<uint32_t, struct can_frame>& frames
    ) = 0;
    
    // ========== 接口导出 ==========
    
    /**
     * @brief 导出状态接口（默认返回空）
     */
    virtual std::vector<hardware_interface::StateInterface> export_state_interfaces() {
        return {};
    }
    
    /**
     * @brief 导出命令接口（默认返回空）
     */
    virtual std::vector<hardware_interface::CommandInterface> export_command_interfaces() {
        return {};
    }

    /**
     * @brief 返回设备希望接收的 CAN header 列表。
     *
     * 默认实现表示不做过滤，沿用当前行为。
     */
    virtual CallbackReturn get_target_receive_headers(std::vector<uint16_t>& headers) {
        headers.clear();
        return CallbackReturn::SUCCESS;
    }
    
    // ========== 状态查询 ==========
    
    const std::string& get_name() const { 
        return device_name_; 
    }
    
    std::shared_ptr<rclcpp::Logger> get_logger() const { 
        return logger_; 
    }
    
    std::weak_ptr<rclcpp::Node> get_node() const { 
        return node_; 
    }

    std::shared_ptr<rclcpp::Clock> get_clock() const { 
        return clock_; 
    }

    /**
     * @brief 获取当前CAN设备的状态，失能/使能/错误等
     * 
     * @return DeviceState 
     */
    virtual DeviceState get_device_state() const = 0;

    // ========== 状态控制 ==========

    /**
     * @brief 用户实现：使能设备（纯虚函数）
     * 
     * 在实时情况下收到 topic 使能命令后调用。正常的实现是使用一个标志位表示状态，
     * 然后在 write 函数中根据标志位发送使能帧或失能帧。
     * 
     * @return CallbackReturn::SUCCESS - 成功设置使能状态
     *         CallbackReturn::ERROR - 设置使能状态失败
     */
    virtual CallbackReturn enable() = 0;

    /**
     * @brief 用户实现：失能设备（纯虚函数）
     * 
     * 在实时情况下收到 topic 失能命令后调用。
     * 
     * @return CallbackReturn::SUCCESS - 成功设置失能状态
     *         CallbackReturn::ERROR - 设置失能状态失败
     */
    virtual CallbackReturn disable() = 0;

    /**
     * @brief 用户实现：归零设备（纯虚函数）
     * 
     * 在实时情况下收到 topic 归零命令后调用。通常用于重置编码器位置等操作。
     * 
     * @return CallbackReturn::SUCCESS - 成功执行归零操作
     *         CallbackReturn::ERROR - 归零操作失败
     */
    virtual CallbackReturn zero() = 0;

    /**
     * @brief 用户实现：获取失能帧（纯虚函数）
     * 
     * 用于在特殊情况下（如错误处理、紧急停止）强制失能设备。
     * 返回的帧会被立即发送，不经过正常的 write 流程。
     * 
     * @return std::vector<can_frame> 用于失能设备的 CAN 帧列表
     */
    virtual std::vector<can_frame> get_disable_frames() = 0;

protected:
    // ========== 用户实现接口 ==========
    
    /**
     * @brief 用户实现：初始化设备参数
     * @param info 配置信息
     * @return 初始化结果
     */
    virtual CallbackReturn on_init(
        const hardware_interface::ComponentInfo& info
    ) = 0;
    
    /**
     * @brief 用户实现：配置设备（可选，默认成功）
     * @param init_frames 输出：初始化帧
     * @return 配置结果
     */
    virtual CallbackReturn on_configure(std::vector<can_frame>& init_frames) = 0;
    
    /**
     * @brief 用户实现：激活设备（可选，默认成功）
     * @param enable_frames 输出：使能帧
     * @return 激活结果
     */
    virtual CallbackReturn on_activate(std::vector<can_frame>& enable_frames) = 0;
    
    /**
     * @brief 用户实现：失能设备（可选，默认成功）
     * @param disable_frames 输出：失能帧
     * @return 失能结果
     */
    virtual CallbackReturn on_deactivate(std::vector<can_frame>& disable_frames) = 0;
    
    /**
     * @brief 用户实现：清理资源（可选，默认成功）
     * @param cleanup_frames 输出：清理帧
     * @return 清理结果
     */
    virtual CallbackReturn on_cleanup(std::vector<can_frame>& cleanup_frames) = 0;

    /**
     * @brief 用户实现：关闭设备（可选，默认成功）
     * @param shutdown_frames 输出：关闭帧
     * @return 关闭结果
     */
    virtual CallbackReturn on_shutdown(std::vector<can_frame>& shutdown_frames) = 0;

private:
    // ========== 成员变量 ==========
    
    std::weak_ptr<rclcpp::Node> node_ = {};
    std::string device_name_;
    std::shared_ptr<rclcpp::Logger> logger_ = nullptr;
    std::shared_ptr<rclcpp::Clock> clock_ = nullptr;
};

};

#endif // RM_CAN_DEVICE_INTERFACE_HPP
