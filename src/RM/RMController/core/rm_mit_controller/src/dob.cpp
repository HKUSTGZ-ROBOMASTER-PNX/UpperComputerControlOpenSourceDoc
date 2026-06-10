#include "rm_mit_controller/utile.hpp"

#include <algorithm>
#include <cmath>

namespace RM_hardware_interface{

DisturbanceObserver::DisturbanceObserver(
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
    const std::string & param_topic_prefix,
    std::string joint_name,
    double control_period_sec,
    double g_bw_default,
    double dob_output_limit_default,
    bool enable_debug_output)
: control_period_sec_(control_period_sec),
  debug_output_enabled_(enable_debug_output)
{
    // DOB 的带宽和输出限幅都保留为动态参数，便于在线调参。
    g_bw_ = std::make_unique<ChangeAbleParam>(
        node,
        build_joint_param_topic(param_topic_prefix, joint_name, "dob_bandwidth"),
        g_bw_default);
    dob_output_limit_ = std::make_unique<ChangeAbleParam>(
        node,
        build_joint_param_topic(param_topic_prefix, joint_name, "dob_output_limit"),
        dob_output_limit_default);

    if(debug_output_enabled_){
        dob_output_raw_publisher_ = node->create_publisher<std_msgs::msg::Float32>(
            "~/" + joint_name + "/ref/dob_output",
            1);
    }
}

double DisturbanceObserver::update(
    double q_vel_measured,
    double tau_command_previous,
    double tau_cg,
    double m_nominal)
{
    m_nominal_ = m_nominal;
    const double wc = std::max(1e-6, std::abs(g_bw_->get_value()));  // 截止频率 (rad/s)
    const double u0 = tau_command_previous - tau_cg;

    // 对输入项 u0 进行低通滤波，对应公式中的 Q(s) * u0。
    const double term1 = low_pass_filter(u0, u0_filtered_prev_);

    // 使用“速度信号先放大再滤波”的形式近似得到 LPF(M_n * q_ddot)。
    // 这里利用了 Q(s) * s = wc - Q(s) * wc，避免直接数值微分。
    const double temp_signal = wc * q_vel_measured;
    const double temp_filtered = low_pass_filter(temp_signal, q_vel_filtered_prev_);
    const double term2 = m_nominal_ * (temp_signal - temp_filtered);

    // 干扰估计值 = 输入滤波项 - 名义惯性响应项。
    double dist_hat = term1 - term2;

    // 刚启动或受到强冲击时，DOB 输出必须受限，避免放大瞬态噪声。
    dist_hat = std::clamp(dist_hat, -dob_output_limit_->get_value(), dob_output_limit_->get_value());

    if(should_publish_debug_output() && dob_output_publisher_->trylock()){
        dob_output_publisher_->msg_.data = dist_hat;
        dob_output_publisher_->unlockAndPublish();
    }

    return dist_hat;
}

void DisturbanceObserver::refresh_debug_output_subscription_cache(){
    if(!debug_output_enabled_){
        has_active_subscriber_cache_.store(false, std::memory_order_relaxed);
        return;
    }

    const bool has_subscriber =
        dob_output_raw_publisher_ &&
        (dob_output_raw_publisher_->get_subscription_count() +
         dob_output_raw_publisher_->get_intra_process_subscription_count()) > 0U;

    if(has_subscriber && !realtime_publisher_ready_.load(std::memory_order_relaxed)){
        dob_output_publisher_ = std::make_shared<RealtimeFloatPublisher>(dob_output_raw_publisher_);
        realtime_publisher_ready_.store(true, std::memory_order_release);
    }

    has_active_subscriber_cache_.store(has_subscriber, std::memory_order_relaxed);
}

void DisturbanceObserver::reset(){
    // 重置滤波内部状态，避免模式切换后沿用旧历史值。
    q_vel_filtered_prev_ = 0.0;
    u0_filtered_prev_ = 0.0;
}

DisturbanceObserver::~DisturbanceObserver() = default;

bool DisturbanceObserver::should_publish_debug_output() const{
    return debug_output_enabled_ &&
           has_active_subscriber_cache_.load(std::memory_order_relaxed) &&
           realtime_publisher_ready_.load(std::memory_order_acquire);
}

double DisturbanceObserver::low_pass_filter(double input, double & filtered_prev){
    const double bandwidth = std::max(1e-6, std::abs(g_bw_->get_value()));
    // 一阶低通滤波离散化：y[k] = alpha * x[k] + (1 - alpha) * y[k-1]
    const double alpha = control_period_sec_ / (control_period_sec_ + 1.0 / bandwidth);
    const double filtered = alpha * input + (1.0 - alpha) * filtered_prev;
    filtered_prev = filtered;
    return filtered;
}

} // namespace RM_hardware_interface
