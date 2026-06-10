#ifndef RM_IMU_G431_ICM42688_HPP_
#define RM_IMU_G431_ICM42688_HPP_

#include "rm_candevice_hardware_interface/can_device_interface.hpp"

#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace RM_hardware_interface {

class RM_IMU_G431ICM42688 : public CANDeviceInterface {
public:
    RM_IMU_G431ICM42688() = default;
    ~RM_IMU_G431ICM42688() override = default;

    CanProcessResult read(const struct can_frame& frame) override;
    hardware_interface::return_type write(
        std::unordered_map<uint32_t, struct can_frame>& frames
    ) override;
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
    CallbackReturn get_target_receive_headers(std::vector<uint16_t>& headers) override;

    DeviceState get_device_state() const override;

    CallbackReturn enable() override;
    CallbackReturn disable() override;
    CallbackReturn zero() override;

    std::vector<can_frame> get_disable_frames() override;

    CallbackReturn on_init(const hardware_interface::ComponentInfo& info) override;
    CallbackReturn on_configure(std::vector<can_frame>& init_frames) override;
    CallbackReturn on_activate(std::vector<can_frame>& enable_frames) override;
    CallbackReturn on_deactivate(std::vector<can_frame>& disable_frames) override;
    CallbackReturn on_cleanup(std::vector<can_frame>& cleanup_frames) override;
    CallbackReturn on_shutdown(std::vector<can_frame>& shutdown_frames) override;

private:
    struct PendingC5Data {
        float w = 0.0F;
        float x = 0.0F;
        std::chrono::steady_clock::time_point received_time{};
        bool valid = false;
    };

    static constexpr uint16_t QUAT_DATA_1_ID = 0x00C5;
    static constexpr uint16_t QUAT_DATA_2_ID = 0x00C6;
    static constexpr std::size_t NO_DECODE_WARNING_THRESHOLD = 500;

    bool decode_float_pair_(const struct can_frame& frame, float& first, float& second) const;
    void clear_pending_c5_();
    void clear_pending_c5_if_expired_(const std::chrono::steady_clock::time_point& now);
    void report_no_decodable_tf_();
    void reset_no_decodable_tf_counter_();
    void publish_transform_(double w, double x, double y, double z);
    void publish_debug_quaternion_(
        const rclcpp::Time& stamp,
        double w,
        double x,
        double y,
        double z
    );

    bool debug_ = false;
    std::string base_link_;
    std::string child_link_;
    std::chrono::nanoseconds pair_timeout_{std::chrono::milliseconds(4)};
    PendingC5Data pending_c5_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_publisher_ = nullptr;
    tf2_msgs::msg::TFMessage tf_message_;
    std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::QuaternionStamped>> debug_quaternion_publisher_ = nullptr;
    std::size_t consecutive_no_decodable_tf_count_ = 0;
};

}  // namespace RM_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RM_IMU_G431ICM42688, RM_hardware_interface::CANDeviceInterface);

#endif  // RM_IMU_G431_ICM42688_HPP_
