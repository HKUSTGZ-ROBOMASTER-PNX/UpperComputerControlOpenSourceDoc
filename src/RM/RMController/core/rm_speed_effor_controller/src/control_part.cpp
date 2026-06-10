#include <algorithm>

#include "rm_speed_effor_controller/rm_speed_effor_controller.hpp"

namespace RM_hardware_interface
{

namespace
{

constexpr double kTwoPi = 6.28318530717958647692;

}  // namespace

controller_interface::return_type RMSpeedEffortController::update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period)
{
    std::chrono::high_resolution_clock::time_point loop_start;
    if(debug_mode_) {
        loop_start = std::chrono::high_resolution_clock::now();
    }

    // 发布时间间隔（debug模式）
    if(debug_mode_) {
        try {
            auto msg = std_msgs::msg::Float32();
            msg.data = (time - last_time_).seconds();
            last_time_ = time;
            debug_time_interval_publisher_->try_publish(msg);
        } catch(const std::exception & e) {
            RCLCPP_ERROR(get_node()->get_logger(),
                  "Exception during publishing debug time interval: %s",
          e.what());
        }
    }

    // 检查看门狗
    bool watchdog_triggered = watch_dog_->is_triggered();

    // 读取 Float32MultiArray 命令
    auto * speed_commands_msg = speed_command_buffer_.readFromRT();
    std::fill(external_commands_.begin(), external_commands_.end(), std::nullopt);

    if(speed_commands_msg && *speed_commands_msg && !watchdog_triggered) {
        if((*speed_commands_msg)->data.size() == motor_controllers_.size()) {
            for(size_t i = 0; i < (*speed_commands_msg)->data.size(); ++i) {
                external_commands_[i] = (*speed_commands_msg)->data[i];
            }
            watch_dog_->set_used();
        } else if(!(*speed_commands_msg)->data.empty()) {
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "Speed command array size (%zu) does not match number of joints (%zu)",
              (*speed_commands_msg)->data.size(), motor_controllers_.size());
        }
    }

    // 为每个电机更新状态和计算控制量
    for(size_t i = 0; i < motor_controllers_.size(); ++i) {

        auto & motor = motor_controllers_[i];

        // 读取状态接口
        size_t state_index_base = i * 2; // 每个电机有 2 个 state interface

        double current_speed = 0.0;
        double current_effort = 0.0;

        try {
            auto speed_optional = state_interfaces_[state_index_base +
                SPEED_STATE_INDEX].get_optional();
            auto effort_optional = state_interfaces_[state_index_base +
                EFFORT_STATE_INDEX].get_optional();

            if(!speed_optional.has_value()) {
                RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                    "Failed to get speed state for joint: %s", motor->joint_name.c_str());
                current_speed = 0.0;
            } else {
                current_speed = speed_optional.value();
            }

            if(!effort_optional.has_value()) {
                RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                    "Failed to get effort state for joint: %s", motor->joint_name.c_str());
                current_effort = 0.0;
            } else {
                current_effort = effort_optional.value();
            }
        } catch(const std::exception & e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Exception reading state for joint %s: %s",
                motor->joint_name.c_str(), e.what());
            return controller_interface::return_type::ERROR;
        }

        // 更新电机状态
        motor->update_state(current_speed, current_effort, external_commands_[i], period);

        // 获取 PID 输出
        double effort_command = motor->get_pid_output();

        // 写入命令接口
        try {
            if(!command_interfaces_[i].set_value(effort_command)) {
                RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                    "Failed to set effort command for joint: %s", motor->joint_name.c_str());
                return controller_interface::return_type::ERROR;
            }
        } catch(const std::exception & e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Exception writing command for joint %s: %s",
                motor->joint_name.c_str(), e.what());
            return controller_interface::return_type::ERROR;
        }

        // 发布状态（debug模式）
        motor->publish_state();
    }

    // 发布循环时间（debug模式）
    if(debug_mode_) {
        auto loop_end = std::chrono::high_resolution_clock::now();
        auto loop_duration = std::chrono::duration_cast<std::chrono::microseconds>(loop_end -
        loop_start);

        try {
            auto msg = std_msgs::msg::Float32();
            msg.data = loop_duration.count() / 1000000.0; // 转换为秒
            debug_loop_time_publisher_->try_publish(msg);
        } catch(const std::exception & e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Exception during publishing loop time: %s",
                  e.what());
        }
    }

    return controller_interface::return_type::OK;
}

// ========== MotorController 实现 ==========

RMSpeedEffortController::MotorController::MotorController(
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
    const std::string & joint_name,
    const std::string & command_topic,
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
    bool chainable,
    bool debug_mode
)
  : joint_name(joint_name), chainable_(chainable), node_(node)
{

    // 初始化摩擦补偿参数
    friction_k_.store(friction_k);
    friction_b_.store(friction_b);
    velocity_state_cutoff_hz_ = velocity_state_cutoff_hz;

    // 创建 PID 控制器
    try {
        pid_controller_ = std::make_shared<DynamicPIDController>(
            node,
            std::string(node->get_name()), // prefix
            joint_name,
            kp,
            kd,
            dead_band,
            ki,
            integral_limit,
            max_output,
            front_feed,
            integral_co_a,
            integral_co_b,
            true,
            derivative_only_on_measurement
        );
    } catch(const std::exception & e) {
        RCLCPP_ERROR(node->get_logger(), "Failed to create PID controller for joint %s: %s",
            joint_name.c_str(), e.what());
        throw;
    }

    // 创建看门狗
    watch_dog_ = std::make_shared<Watchdog>(time_out);

    // 创建导出接口
    export_speed_command_chain_ = std::make_shared<double>(0.0);

    if(!chainable_) {
        // 非 chainable 模式，订阅独立的速度命令话题
        std::string topic = command_topic + "/" + joint_name;
        speed_command_subscriber_ = node->create_subscription<std_msgs::msg::Float32>(
            topic, 1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->speed_command_buffer_.writeFromNonRT(msg->data);
                if(this->watch_dog_) {
                    this->watch_dog_->reset();
                }
            }
        );
        RCLCPP_INFO(node->get_logger(), "Created speed command subscriber for joint %s: %s",
            joint_name.c_str(), topic.c_str());
    }

    // 摩擦补偿参数订阅器
    {
        std::string prefix = std::string(node->get_name()) + "/" + joint_name;
        friction_k_subscriber_ = node->create_subscription<std_msgs::msg::Float32>(
            prefix + "/friction_co", 1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->friction_k_.store(msg->data);
            }
        );

        friction_b_subscriber_ = node->create_subscription<std_msgs::msg::Float32>(
            prefix + "/static_friction", 1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->friction_b_.store(msg->data);
            }
        );
    }

    // 如果是 debug 模式，创建发布器
    if(debug_mode) {

        debug_mode_ = true;

        std::string prefix = std::string(node->get_name()) + "/" + joint_name;

        // 状态发布器
        velocity_state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
            node->create_publisher<std_msgs::msg::Float32>(prefix + "/state/velocity", 1)
        );

        velocity_raw_state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
            node->create_publisher<std_msgs::msg::Float32>(prefix + "/state/velocity_raw", 1)
        );

        effort_state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
            node->create_publisher<std_msgs::msg::Float32>(prefix + "/state/effort", 1)
        );

        // 参考值发布器
        velocity_reference_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
            node->create_publisher<std_msgs::msg::Float32>(prefix + "/reference/velocity", 1)
        );

        effort_reference_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
            node->create_publisher<std_msgs::msg::Float32>(prefix + "/reference/effort", 1)
        );

        RCLCPP_INFO(node->get_logger(), "Created debug publishers and subscribers for joint: %s",
        joint_name.c_str());
    } else {
        debug_mode_ = false;
    }
}

void RMSpeedEffortController::MotorController::update_state(
    const double & current_speed,
    const double & current_effort,
    const std::optional<double> & external_speed_command,
    const rclcpp::Duration & period
)
{
    // 更新当前状态
    raw_current_speed_ = current_speed;
    filtered_current_speed_ = filter_velocity_state(current_speed, period);
    current_speed_ = filtered_current_speed_;
    current_effort_ = current_effort;

    speed_command_ = 0.0;

    // 确定速度命令
    if(chainable_) {
        // chainable 模式：从导出接口读取
        if(export_speed_command_chain_) {
            speed_command_ = *export_speed_command_chain_;
        } else {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                "Exported speed command pointer is null for joint: %s", joint_name.c_str());
            speed_command_ = 0.0;
        }
    } else {
        // 非 chainable 模式
        if(external_speed_command.has_value()) {
            // 使用外部传入的命令（来自 Float32MultiArray）
            speed_command_ = external_speed_command.value();
        } else {
            // 从独立话题的 buffer 读取
            auto topic_command = speed_command_buffer_.readFromRT();
            if(topic_command && !watch_dog_->is_triggered()) {
                speed_command_ = *topic_command;
                watch_dog_->set_used();
            } else {
                // 如果没有命令，保持当前命令不变
                RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                    "No speed command received for joint: %s, maintaining previous command: %f",
                    joint_name.c_str(), speed_command_);
            }
        }
    }

    // 使用 PID 控制器计算输出
    double pid_output = pid_controller_->compute(speed_command_, current_speed_);

    // 添加摩擦补偿：t = k*v + b*sign(ref_v)
    double friction_compensation = 0.0;
    if(std::abs(speed_command_) > 1e-6) { // 速度不为0时才补偿
        friction_compensation = friction_k_.load() * current_speed_ +
          friction_b_.load() * std::copysign(1.0, speed_command_);
    }

    effort_command_ = pid_output + friction_compensation;

    effort_command_ = pid_controller_->output_limit(effort_command_);
}

double RMSpeedEffortController::MotorController::get_pid_output()
{
    return effort_command_;
}

void RMSpeedEffortController::MotorController::reset_velocity_filter()
{
    current_speed_ = 0.0;
    raw_current_speed_ = 0.0;
    filtered_current_speed_ = 0.0;
    velocity_filter_initialized_ = false;
}

double RMSpeedEffortController::MotorController::filter_velocity_state(
    const double & raw_speed,
    const rclcpp::Duration & period
)
{
    if(velocity_state_cutoff_hz_ <= 0.0 || !std::isfinite(velocity_state_cutoff_hz_)) {
        filtered_current_speed_ = raw_speed;
        velocity_filter_initialized_ = false;
        return filtered_current_speed_;
    }

    const double dt = period.seconds();
    if(dt <= 0.0 || !std::isfinite(dt) || !std::isfinite(raw_speed)) {
        filtered_current_speed_ = raw_speed;
        velocity_filter_initialized_ = false;
        return filtered_current_speed_;
    }

    if(!velocity_filter_initialized_) {
        filtered_current_speed_ = raw_speed;
        velocity_filter_initialized_ = true;
        return filtered_current_speed_;
    }

    const double tau = 1.0 / (kTwoPi * velocity_state_cutoff_hz_);
    const double alpha = dt / (tau + dt);
    filtered_current_speed_ = alpha * raw_speed + (1.0 - alpha) * filtered_current_speed_;
    return filtered_current_speed_;
}

void RMSpeedEffortController::MotorController::publish_state()
{

    // 只在 debug 模式下发布（判断 publisher 是否存在）
    if(!debug_mode_) {
        return;
    }

    try {
        if(velocity_state_publisher_->trylock()) {
            velocity_state_publisher_->msg_.data = current_speed_;
            velocity_state_publisher_->unlockAndPublish();
        }
    } catch(const std::exception & e) {
        RCLCPP_ERROR(node_->get_logger(), "Exception publishing velocity state for %s: %s",
            joint_name.c_str(), e.what());
    }

    try {
        if(velocity_raw_state_publisher_->trylock()) {
            velocity_raw_state_publisher_->msg_.data = raw_current_speed_;
            velocity_raw_state_publisher_->unlockAndPublish();
        }
    } catch(const std::exception & e) {
        RCLCPP_ERROR(node_->get_logger(), "Exception publishing raw velocity state for %s: %s",
            joint_name.c_str(), e.what());
    }

    try {
        if(effort_state_publisher_->trylock()) {
            effort_state_publisher_->msg_.data = current_effort_;
            effort_state_publisher_->unlockAndPublish();
        }
    } catch(const std::exception & e) {
        RCLCPP_ERROR(node_->get_logger(), "Exception publishing effort state for %s: %s",
            joint_name.c_str(), e.what());
    }

    try {
        if(velocity_reference_publisher_->trylock()) {
            velocity_reference_publisher_->msg_.data = speed_command_;
            velocity_reference_publisher_->unlockAndPublish();
        }
    } catch(const std::exception & e) {
        RCLCPP_ERROR(node_->get_logger(), "Exception publishing velocity reference for %s: %s",
            joint_name.c_str(), e.what());
    }

    try {
        if(effort_reference_publisher_->trylock()) {
            effort_reference_publisher_->msg_.data = effort_command_;
            effort_reference_publisher_->unlockAndPublish();
        }
    } catch(const std::exception & e) {
        RCLCPP_ERROR(node_->get_logger(), "Exception publishing effort reference for %s: %s",
            joint_name.c_str(), e.what());
    }
}

} // namespace RM_hardware_interface
