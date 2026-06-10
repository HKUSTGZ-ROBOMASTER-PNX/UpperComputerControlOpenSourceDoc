#include "rm_imu_g431_icm42688/rm_imu_g431_icm42688.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace RM_hardware_interface {

namespace {

constexpr double kMinQuaternionNorm = 1e-6;

uint32_t normalize_can_id(canid_t can_id){
    return static_cast<uint32_t>(can_id & CAN_EFF_MASK);
}

}  // namespace

bool RM_IMU_G431ICM42688::decode_float_pair_(
    const struct can_frame& frame,
    float& first,
    float& second
) const{
    if(frame.can_dlc < (sizeof(float) * 2U)){
        RCLCPP_WARN_THROTTLE(
            *get_logger(),
            *get_clock(),
            1000,
            "IMU %s received frame 0x%X with invalid DLC %u",
            get_name().c_str(),
            static_cast<unsigned int>(normalize_can_id(frame.can_id)),
            static_cast<unsigned int>(frame.can_dlc)
        );
        return false;
    }

    std::memcpy(&first, frame.data, sizeof(float));
    std::memcpy(&second, frame.data + sizeof(float), sizeof(float));
    return true;
}

void RM_IMU_G431ICM42688::clear_pending_c5_(){
    pending_c5_.valid = false;
    pending_c5_.w = 0.0F;
    pending_c5_.x = 0.0F;
    pending_c5_.received_time = std::chrono::steady_clock::time_point{};
}

void RM_IMU_G431ICM42688::clear_pending_c5_if_expired_(
    const std::chrono::steady_clock::time_point& now
){
    if(!pending_c5_.valid){
        return;
    }

    if(now - pending_c5_.received_time <= pair_timeout_){
        return;
    }

    RCLCPP_WARN_THROTTLE(
        *get_logger(),
        *get_clock(),
        1000,
        "IMU %s discarding stale C5 frame older than %.3f ms",
        get_name().c_str(),
        std::chrono::duration<double, std::milli>(pair_timeout_).count()
    );
    clear_pending_c5_();
}

void RM_IMU_G431ICM42688::report_no_decodable_tf_(){
    consecutive_no_decodable_tf_count_++;
    if(consecutive_no_decodable_tf_count_ < NO_DECODE_WARNING_THRESHOLD){
        return;
    }

    RCLCPP_WARN(
        *get_logger(),
        "IMU %s failed to decode a complete TF frame for %zu consecutive read() calls.",
        get_name().c_str(),
        consecutive_no_decodable_tf_count_
    );
    consecutive_no_decodable_tf_count_ = 0;
}

void RM_IMU_G431ICM42688::reset_no_decodable_tf_counter_(){
    consecutive_no_decodable_tf_count_ = 0;
}

void RM_IMU_G431ICM42688::publish_transform_(double w, double x, double y, double z){
    if(!tf_publisher_){
        RCLCPP_WARN_THROTTLE(
            *get_logger(),
            *get_clock(),
            1000,
            "IMU %s TF publisher is not ready",
            get_name().c_str()
        );
        return;
    }

    const auto stamp = get_clock()->now();
    auto& transform = tf_message_.transforms[0];
    transform.header.stamp = stamp;
    transform.header.frame_id = base_link_;
    transform.child_frame_id = child_link_;
    transform.transform.translation.x = 0.0;
    transform.transform.translation.y = 0.0;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation.w = w;
    transform.transform.rotation.x = x;
    transform.transform.rotation.y = y;
    transform.transform.rotation.z = z;
    tf_publisher_->publish(tf_message_);
    reset_no_decodable_tf_counter_();

    publish_debug_quaternion_(stamp, w, x, y, z);
}

void RM_IMU_G431ICM42688::publish_debug_quaternion_(
    const rclcpp::Time& stamp,
    double w,
    double x,
    double y,
    double z
){
    if(!debug_ || !debug_quaternion_publisher_){
        return;
    }

    if(!debug_quaternion_publisher_->trylock()){
        return;
    }

    debug_quaternion_publisher_->msg_.header.stamp = stamp;
    debug_quaternion_publisher_->msg_.header.frame_id = base_link_;
    debug_quaternion_publisher_->msg_.quaternion.w = w;
    debug_quaternion_publisher_->msg_.quaternion.x = x;
    debug_quaternion_publisher_->msg_.quaternion.y = y;
    debug_quaternion_publisher_->msg_.quaternion.z = z;
    debug_quaternion_publisher_->unlockAndPublish();
}

CanProcessResult RM_IMU_G431ICM42688::read(const struct can_frame& frame){
    const auto normalized_can_id = normalize_can_id(frame.can_id);
    if(
        normalized_can_id != static_cast<uint32_t>(QUAT_DATA_1_ID) &&
        normalized_can_id != static_cast<uint32_t>(QUAT_DATA_2_ID)
    ){
        return CanProcessResult::NOT_FOR_ME;
    }

    // 数据流入口：
    // 1. 先过滤成只处理 C5/C6；
    // 2. 再基于本地单调时钟淘汰过期的待配对 C5；
    // 3. 之后只允许严格的 C5 -> C6 顺序继续向下流动。
    const auto now = std::chrono::steady_clock::now();
    clear_pending_c5_if_expired_(now);

    if(normalized_can_id == static_cast<uint32_t>(QUAT_DATA_1_ID)){
        // 新的 C5 会直接覆盖旧的待配对状态。
        // 这样 C5a -> C5b -> C6 的情况下，只会使用最新的 C5b。
        clear_pending_c5_();

        float w = 0.0F;
        float x = 0.0F;
        if(!decode_float_pair_(frame, w, x)){
            report_no_decodable_tf_();
            return CanProcessResult::SUCCESS;
        }

        if(!std::isfinite(w) || !std::isfinite(x)){
            RCLCPP_WARN_THROTTLE(
                *get_logger(),
                *get_clock(),
                1000,
                "IMU %s received invalid C5 quaternion data",
                get_name().c_str()
            );
            report_no_decodable_tf_();
            return CanProcessResult::SUCCESS;
        }

        // C5 只负责提供前半部分 w/x，并启动一次“等待 C6”的窗口。
        pending_c5_.w = w;
        pending_c5_.x = x;
        pending_c5_.received_time = now;
        pending_c5_.valid = true;
        report_no_decodable_tf_();
        return CanProcessResult::SUCCESS;
    }

    // 走到这里说明当前帧是 C6。没有待配对的 C5 时，C6 必须被直接丢弃。
    if(!pending_c5_.valid){
        report_no_decodable_tf_();
        return CanProcessResult::SUCCESS;
    }

    // 即使读循环还在继续，过了有效窗口的 C5 也不能再和当前 C6 组成完整姿态。
    if(now - pending_c5_.received_time > pair_timeout_){
        RCLCPP_WARN_THROTTLE(
            *get_logger(),
            *get_clock(),
            1000,
            "IMU %s dropped C6 because the pending C5 is stale",
            get_name().c_str()
        );
        clear_pending_c5_();
        report_no_decodable_tf_();
        return CanProcessResult::SUCCESS;
    }

    float y = 0.0F;
    float z = 0.0F;
    if(!decode_float_pair_(frame, y, z)){
        clear_pending_c5_();
        report_no_decodable_tf_();
        return CanProcessResult::SUCCESS;
    }

    // 在清空 pending 之前先把 C5 中的 w/x 取出来，随后拼上当前 C6 的 y/z。
    // 这保证每一对完整包最多只会触发一次 TF。
    const double w = static_cast<double>(pending_c5_.w);
    const double x = static_cast<double>(pending_c5_.x);
    clear_pending_c5_();

    if(!std::isfinite(y) || !std::isfinite(z)){
        RCLCPP_WARN_THROTTLE(
            *get_logger(),
            *get_clock(),
            1000,
                "IMU %s received invalid C6 quaternion data",
                get_name().c_str()
            );
            report_no_decodable_tf_();
        return CanProcessResult::SUCCESS;
    }

    const double y_double = static_cast<double>(y);
    const double z_double = static_cast<double>(z);
    const double norm = std::sqrt(
        w * w +
        x * x +
        y_double * y_double +
        z_double * z_double
    );
    if(!std::isfinite(norm) || norm <= kMinQuaternionNorm){
        RCLCPP_WARN_THROTTLE(
            *get_logger(),
            *get_clock(),
            1000,
            "IMU %s received quaternion with invalid norm",
            get_name().c_str()
        );
        report_no_decodable_tf_();
        return CanProcessResult::SUCCESS;
    }

    // 发布前统一归一化。这里是整个数据流的出口：只有完整且合法的一对 C5/C6
    // 才会走到 TF 发布，不会因为控制循环重复发送旧结果。
    publish_transform_(
        w / norm,
        x / norm,
        y_double / norm,
        z_double / norm
    );
    return CanProcessResult::SUCCESS;
}

hardware_interface::return_type RM_IMU_G431ICM42688::write(
    std::unordered_map<uint32_t, struct can_frame>& frames
){
    (void) frames;
    return hardware_interface::return_type::OK;
}

std::vector<hardware_interface::StateInterface> RM_IMU_G431ICM42688::export_state_interfaces(){
    return {};
}

std::vector<hardware_interface::CommandInterface> RM_IMU_G431ICM42688::export_command_interfaces(){
    return {};
}

CallbackReturn RM_IMU_G431ICM42688::get_target_receive_headers(std::vector<uint16_t>& headers){
    headers = {0xC5, 0xC6};
    return CallbackReturn::SUCCESS;
}

DeviceState RM_IMU_G431ICM42688::get_device_state() const{
    return DeviceState::ENABLED;
}

CallbackReturn RM_IMU_G431ICM42688::enable(){
    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_IMU_G431ICM42688::disable(){
    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_IMU_G431ICM42688::zero(){
    return CallbackReturn::SUCCESS;
}

std::vector<can_frame> RM_IMU_G431ICM42688::get_disable_frames(){
    return {};
}

CallbackReturn RM_IMU_G431ICM42688::on_init(const hardware_interface::ComponentInfo& info){
    // 初始化阶段只做三件事：
    // 1. 读取并校验参数；
    // 2. 建立 TF/调试发布器；
    // 3. 清空运行时缓存，让 read() 从一个干净状态开始。
    auto debug_it = info.parameters.find("debug");
    if(debug_it != info.parameters.end()){
        try{
            debug_ = hardware_interface::parse_bool(debug_it->second);
        }
        catch(const std::exception& e){
            RCLCPP_ERROR(
                *get_logger(),
                "IMU %s failed to parse debug parameter: %s",
                get_name().c_str(),
                e.what()
            );
            return CallbackReturn::ERROR;
        }
    }

    // base_link / child_link 直接决定后续 TF 的 frame_id 和 child_frame_id。
    auto base_link_it = info.parameters.find("base_link");
    if(base_link_it == info.parameters.end() || base_link_it->second.empty()){
        RCLCPP_ERROR(*get_logger(), "IMU %s missing required parameter 'base_link'", get_name().c_str());
        return CallbackReturn::ERROR;
    }
    base_link_ = base_link_it->second;

    auto child_link_it = info.parameters.find("child_link");
    if(child_link_it == info.parameters.end() || child_link_it->second.empty()){
        RCLCPP_ERROR(*get_logger(), "IMU %s missing required parameter 'child_link'", get_name().c_str());
        return CallbackReturn::ERROR;
    }
    child_link_ = child_link_it->second;

    // pair_timeout_ms 决定一个 C5 能在内存里“等待”多久。
    // 这个时间窗只影响配对有效性，不影响 TF 的发布频率。
    auto timeout_it = info.parameters.find("pair_timeout_ms");
    if(timeout_it != info.parameters.end()){
        try{
            const double pair_timeout_ms = std::stod(timeout_it->second);
            if(pair_timeout_ms <= 0.0){
                RCLCPP_ERROR(
                    *get_logger(),
                    "IMU %s has invalid pair_timeout_ms: %s",
                    get_name().c_str(),
                    timeout_it->second.c_str()
                );
                return CallbackReturn::ERROR;
            }
            pair_timeout_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double, std::milli>(pair_timeout_ms)
            );
        }
        catch(const std::exception& e){
            RCLCPP_ERROR(
                *get_logger(),
                "IMU %s failed to parse pair_timeout_ms: %s",
                get_name().c_str(),
                e.what()
            );
            return CallbackReturn::ERROR;
        }
    }

    auto node_ptr = get_node().lock();
    if(!node_ptr){
        RCLCPP_ERROR(
            *get_logger(),
            "IMU %s failed to lock node during initialization",
            get_name().c_str()
        );
        return CallbackReturn::ERROR;
    }

    // TF 是正式输出，所以在初始化时就把固定不变的 frame 信息预填好，
    // read() 里只需要更新时间戳和四元数，减少运行期分支。
    tf_publisher_ = node_ptr->create_publisher<tf2_msgs::msg::TFMessage>(
        "/tf",
        rclcpp::QoS(rclcpp::KeepLast(100))
    );
    tf_message_.transforms.resize(1);
    tf_message_.transforms[0].header.frame_id = base_link_;
    tf_message_.transforms[0].child_frame_id = child_link_;
    tf_message_.transforms[0].transform.translation.x = 0.0;
    tf_message_.transforms[0].transform.translation.y = 0.0;
    tf_message_.transforms[0].transform.translation.z = 0.0;

    // debug 话题只用于观察最终归一化后的姿态，不参与正式控制链路。
    if(debug_){
        debug_quaternion_publisher_ =
            std::make_shared<realtime_tools::RealtimePublisher<geometry_msgs::msg::QuaternionStamped>>(
                node_ptr->create_publisher<geometry_msgs::msg::QuaternionStamped>(
                    get_name() + "/debug/quaternion",
                    10
                )
            );
        debug_quaternion_publisher_->msg_.header.frame_id = base_link_;
    }

    clear_pending_c5_();

    RCLCPP_INFO(
        *get_logger(),
        "IMU %s initialized with base_link='%s', child_link='%s', debug=%s, pair_timeout_ms=%.3f",
        get_name().c_str(),
        base_link_.c_str(),
        child_link_.c_str(),
        debug_ ? "true" : "false",
        std::chrono::duration<double, std::milli>(pair_timeout_).count()
    );
    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_IMU_G431ICM42688::on_configure(std::vector<can_frame>&){
    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_IMU_G431ICM42688::on_activate(std::vector<can_frame>&){
    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_IMU_G431ICM42688::on_deactivate(std::vector<can_frame>&){
    clear_pending_c5_();
    reset_no_decodable_tf_counter_();
    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_IMU_G431ICM42688::on_cleanup(std::vector<can_frame>&){
    clear_pending_c5_();
    reset_no_decodable_tf_counter_();
    debug_quaternion_publisher_.reset();
    tf_publisher_.reset();
    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_IMU_G431ICM42688::on_shutdown(std::vector<can_frame>&){
    clear_pending_c5_();
    reset_no_decodable_tf_counter_();
    debug_quaternion_publisher_.reset();
    tf_publisher_.reset();
    return CallbackReturn::SUCCESS;
}

}  // namespace RM_hardware_interface
