#ifndef RM_MIT_CONTROLLER__UTILE_HPP_
#define RM_MIT_CONTROLLER__UTILE_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/float32.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "pinocchio/multibody/model.hpp"

namespace RM_hardware_interface{

/**
 * @brief 按 `prefix/joint/param` 规则构造单关节动态参数话题。
 */
std::string build_joint_param_topic(
    const std::string & param_topic_prefix,
    const std::string & joint_name,
    const std::string & param_name);

/**
 * @brief 为单个关节维护 state/ref 六个调试发布器及其订阅缓存。
 *
 * 该结构只负责发布链路和订阅缓存，不参与控制计算。
 */
struct JointStateRefDebugPublisher{
    using FloatPublisher = rclcpp::Publisher<std_msgs::msg::Float32>;
    using FloatPublisherPtr = FloatPublisher::SharedPtr;
    using RealtimeFloatPublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Float32>;
    using RealtimeFloatPublisherPtr = std::shared_ptr<RealtimeFloatPublisher>;

    FloatPublisherPtr state_vel_raw_publisher{nullptr};
    FloatPublisherPtr state_effort_raw_publisher{nullptr};
    FloatPublisherPtr state_position_raw_publisher{nullptr};
    FloatPublisherPtr ref_position_raw_publisher{nullptr};
    FloatPublisherPtr ref_velocity_raw_publisher{nullptr};
    FloatPublisherPtr ref_effort_raw_publisher{nullptr};

    RealtimeFloatPublisherPtr state_vel_publisher{nullptr};
    RealtimeFloatPublisherPtr state_effort_publisher{nullptr};
    RealtimeFloatPublisherPtr state_position_publisher{nullptr};
    RealtimeFloatPublisherPtr ref_position_publisher{nullptr};
    RealtimeFloatPublisherPtr ref_velocity_publisher{nullptr};
    RealtimeFloatPublisherPtr ref_effort_publisher{nullptr};

    std::atomic<bool> has_active_subscriber_cache_{false};
    std::atomic<bool> realtime_publishers_ready_{false};

    JointStateRefDebugPublisher();
    JointStateRefDebugPublisher(
        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
        const std::string & joint_name);
    JointStateRefDebugPublisher(const JointStateRefDebugPublisher &) = delete;
    JointStateRefDebugPublisher & operator=(const JointStateRefDebugPublisher &) = delete;
    JointStateRefDebugPublisher(JointStateRefDebugPublisher && other) noexcept;
    JointStateRefDebugPublisher & operator=(JointStateRefDebugPublisher && other) noexcept;

    void publish(
        double state_position,
        double state_velocity,
        double state_effort,
        double ref_position,
        double ref_velocity,
        double ref_effort);

    void refresh_subscription_cache();
    bool has_active_subscriber() const noexcept;

private:
    static bool has_subscribers(const FloatPublisherPtr & publisher);
};

/**
 * @brief 通过话题动态更新的标量参数包装。
 *
 * 控制器在 RT 路径中只读取 `value_`，订阅回调在非 RT 线程中写入。
 */
struct ChangeAbleParam{
    using UniquePtr = std::unique_ptr<ChangeAbleParam>;

    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> subscription_{nullptr};
    std::atomic<double> value_{0.0};

    ChangeAbleParam(
        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
        const std::string & topic_name,
        double default_value);
    ChangeAbleParam(const ChangeAbleParam &) = delete;
    ChangeAbleParam & operator=(const ChangeAbleParam &) = delete;
    ChangeAbleParam(ChangeAbleParam &&) = delete;
    ChangeAbleParam & operator=(ChangeAbleParam &&) = delete;

    double get_value() const noexcept;
};

/**
 * @brief 单关节 MIT 阻抗控制参数集合。
 *
 * 内部维护 kp/kd/dead_band/max_output 四个可动态更新参数，并提供
 * 一次完整的关节阻抗输出计算。
 */
class JointControlParam{
public:
    JointControlParam(
        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
        const std::string & param_topic_prefix,
        const std::string & joint_name,
        double init_kp,
        double init_kd,
        double init_dead_band,
        double init_max_output);

    double compute(
        double target_position,
        double target_velocity,
        double position,
        double velocity,
        double c_ff,
        bool correct_velocity = false) const;

    void clear_integral() noexcept;

    double get_kp() const noexcept;
    double get_kd() const noexcept;
    double get_dead_band() const noexcept;
    double get_max_output() const noexcept;

private:
    ChangeAbleParam kp_;
    ChangeAbleParam kd_;
    ChangeAbleParam dead_band_;
    ChangeAbleParam max_output_;
};

// DOB 观测器
class DisturbanceObserver{
public:
    using FloatPublisher = rclcpp::Publisher<std_msgs::msg::Float32>;
    using FloatPublisherPtr = FloatPublisher::SharedPtr;
    using RealtimeFloatPublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Float32>;
    using RealtimeFloatPublisherPtr = std::shared_ptr<RealtimeFloatPublisher>;

    /**
     * 构造函数
     * @param node 用于创建参数订阅者和调试发布器的生命周期节点
     * @param param_topic_prefix 动态参数话题前缀
     * @param joint_name 机械臂关节名称
     * @param control_period_sec 控制周期，单位秒
     * @param g_bw_default 观测器带宽默认值，单位 rad/s
     * @param dob_output_limit_default 观测器输出上限默认值
     */
    DisturbanceObserver(
        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
        const std::string & param_topic_prefix,
        std::string joint_name,
        double control_period_sec,
        double g_bw_default,
        double dob_output_limit_default,
        bool enable_debug_output);

    /**
     * 更新观测器输出。
     * @param q_vel_measured 关节速度测量值
     * @param tau_command_previous 上一时刻控制输入/力矩
     * @param tau_cg 已知补偿项，当前调用点会传入模型补偿和可选摩擦补偿后的前馈项
     * @param m_nominal 名义惯量
     */
    double update(
        double q_vel_measured,
        double tau_command_previous,
        double tau_cg,
        double m_nominal);

    void refresh_debug_output_subscription_cache();
    void reset();
    ~DisturbanceObserver();

private:
    // --- 参数 ---

    // 观测器带宽 (rad/s)，即 cutoff frequency
    ChangeAbleParam::UniquePtr g_bw_;
    // 观测器输出上限
    ChangeAbleParam::UniquePtr dob_output_limit_;
    // 名义惯量
    double m_nominal_{0.0};
    // 控制周期
    double control_period_sec_{0.0};

    // --- 内部状态变量 ---

    // 上一时刻的速度滤波值
    double q_vel_filtered_prev_{0.0};
    // 上一时刻的输入滤波值
    double u0_filtered_prev_{0.0};
    FloatPublisherPtr dob_output_raw_publisher_{nullptr};
    RealtimeFloatPublisherPtr dob_output_publisher_{nullptr};
    std::atomic<bool> has_active_subscriber_cache_{false};
    std::atomic<bool> realtime_publisher_ready_{false};
    bool debug_output_enabled_{false};

    bool should_publish_debug_output() const;
    double low_pass_filter(double input, double & filtered_prev);
};

/***
 * @brief: 获取子机械臂模型
 * @param start_joint: 子机械臂起始关节名称
 * @param end_joint: 子机械臂终止关节名称
 * @param full_model: 完整机械臂模型
 * @return: 子机械臂模型指针
 */
std::unique_ptr<pinocchio::Model> get_sub_arm(
    std::string start_joint, 
    std::string end_joint,
    const pinocchio::Model & full_model);

} // namespace RM_hardware_interface


#endif // RM_MIT_CONTROLLER__UTILE_HPP_
