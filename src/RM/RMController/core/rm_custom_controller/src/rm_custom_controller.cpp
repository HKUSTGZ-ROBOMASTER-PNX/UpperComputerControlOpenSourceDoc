#include "rm_custom_controller/rm_custom_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <sstream>

#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "yaml-cpp/yaml.h"

namespace rm_custom_controller {

namespace {
[[maybe_unused]]
rclcpp::Duration to_duration(double seconds)
{
    return rclcpp::Duration::from_seconds(seconds);
}
}  // namespace

JointTrajectory calculate_trajectory(
    double current_pos,
    double current_vel,
    double target_pos,
    double max_vel,
    double max_acc,
    double gap_threshold)
{
    JointTrajectory traj;

    // 检查位置差值是否在死区内
    const double diff = target_pos - current_pos;
    if (std::abs(diff) <= gap_threshold) {
        return traj;  // 无需动作返回空轨迹
    }

    // 确定运动方向符号（正向或负向）
    const double sgn = diff >= 0.0 ? 1.0 : -1.0;
    const double dist = std::abs(diff);  // 距离（标量，总是正数）
    
    // 将当前速度投影到运动方向上
    // 如果当前速度与运动方向相反，v0 为负，需要先制动再加速
    const double v0 = current_vel * sgn;

    // 确保速度和加速度限制有效，处理无穷大情况
    const double v_max_abs = std::isinf(max_vel) ? 10.0 : std::max(1e-6, std::abs(max_vel));
    const double a_max_abs = std::isinf(max_acc) ? 10.0 : std::max(1e-6, std::abs(max_acc));
    
    // 将初始速度限制在允许范围内 [-v_max, v_max]
    const double v0_clamped = std::clamp(v0, -v_max_abs, v_max_abs);

    // 计算从 v0 加速到 v_max 需要的时间和距离
    const double t_acc_to_vmax = std::max(0.0, (v_max_abs - v0_clamped) / a_max_abs);
    const double s_acc_to_vmax = v0_clamped * t_acc_to_vmax + 0.5 * a_max_abs * t_acc_to_vmax * t_acc_to_vmax;
    
    // 从 v_max 减速到 0 需要的距离
    const double s_dec_from_vmax = v_max_abs * v_max_abs / (2.0 * a_max_abs);

    // 默认使用梯形轨迹参数
    double v_peak = v_max_abs;
    double t_acc = 0.0;
    double t_cruise = 0.0;
    double t_dec = 0.0;
    double t_total = 0.0;

    // 判断是三角形轨迹还是梯形轨迹
    if (dist < s_acc_to_vmax + s_dec_from_vmax) {
        // 三角形轨迹：距离不够达到最大速度
        // 求解方程：(v_peak^2 - v0^2)/(2*a) + v_peak^2/(2*a) = dist
        // 简化：v_peak^2 * (1 + 1)/(2*a) - v0^2/(2*a) = dist
        // 得到：v_peak = sqrt(a*dist + v0^2/2)
        const double v_peak_squared = a_max_abs * dist + 0.5 * v0_clamped * v0_clamped;
        v_peak = std::sqrt(std::max(0.0, v_peak_squared));
        
        t_acc = (v_peak - v0_clamped) / a_max_abs;
        t_dec = v_peak / a_max_abs;
        t_cruise = 0.0;
        t_total = t_acc + t_dec;
    } else {
        // 梯形轨迹：可以达到最大速度并保持一段时间
        t_acc = t_acc_to_vmax;
        t_dec = v_max_abs / a_max_abs;
        t_cruise = (dist - s_acc_to_vmax - s_dec_from_vmax) / v_max_abs;
        t_total = t_acc + t_cruise + t_dec;
    }

    // 安全检查：确保时间为正且有效
    if (t_total < 1e-9 || std::isnan(t_total) || std::isinf(t_total)) {
        RCLCPP_WARN(
            rclcpp::get_logger("RMCustomController"),
            "Invalid trajectory time: %.3f s (acc: %.3f, cruise: %.3f, dec: %.3f), inputs: dist=%.3f, v0=%.3f, vmax=%.3f, amax=%.3f",
            t_total, t_acc, t_cruise, t_dec, dist, v0_clamped, v_max_abs, a_max_abs);
        return traj;  // 异常情况，返回空轨迹
    }

    // 构造轨迹拐点（带方向符号）
    // 1. 起点
    JointTimePoint start;
    start.time_from_start = 0.0;
    start.velocity = current_vel;
    start.position = current_pos;
    traj.points.push_back(start);

    // 2. 加速结束点
    const double accel_end_vel = sgn * (v0_clamped + a_max_abs * t_acc);
    const double accel_end_pos = current_pos + sgn * (v0_clamped * t_acc + 0.5 * a_max_abs * t_acc * t_acc);
    
    JointTimePoint accel_end;
    accel_end.time_from_start = t_acc;
    accel_end.velocity = accel_end_vel;
    accel_end.position = accel_end_pos;
    traj.points.push_back(accel_end);

    // 3. 匀速结束点（如果有匀速段）
    if (t_cruise > 1e-9) {
        const double cruise_end_time = t_acc + t_cruise;
        const double cruise_end_pos = accel_end_pos + sgn * (v_peak * t_cruise);
        
        JointTimePoint cruise_end;
        cruise_end.time_from_start = cruise_end_time;
        cruise_end.velocity = sgn * v_peak;
        cruise_end.position = cruise_end_pos;
        traj.points.push_back(cruise_end);
    }

    // 4. 终点（减速结束）
    JointTimePoint end;
    end.time_from_start = t_total;
    end.velocity = 0.0;
    end.position = target_pos;
    traj.points.push_back(end);

    // 输出轨迹信息用于调试
    RCLCPP_DEBUG(
        rclcpp::get_logger("RMCustomController"),
        "Generated trajectory: total %.3fs (acc: %.3fs, cruise: %.3fs, dec: %.3fs), pos: %.3f→%.3f (Δ%.3f), vel: %.3f→%.3f",
        t_total, t_acc, t_cruise, t_dec,
        current_pos, target_pos, diff,
        current_vel, accel_end_vel
    );

    return traj;
}

RMCustomController::RMCustomController()
: RMCustomController(rclcpp::NodeOptions())
{
}

RMCustomController::RMCustomController(const rclcpp::NodeOptions & options)
: Node("rm_custom_controller", options)
{
    load_parameters();
    load_joint_limits();

    // 初始化关节名到索引的映射，后续不再修改
    for (size_t i = 0; i < master_joint_names_.size(); ++i) {
        master_index_map_.emplace(master_joint_names_[i], static_cast<int>(i));
    }
    for (size_t i = 0; i < slave_joint_names_.size(); ++i) {
        slave_index_map_.emplace(slave_joint_names_[i], static_cast<int>(i));
    }

    // 以配置的 master 初始位置填充一次主臂状态，便于在未收到主臂消息前仍有目标可用。
    master_state_.positions = Eigen::VectorXd::Map(
        master_joint_init_pos_.data(), master_joint_init_pos_.size());
    master_state_.velocities = Eigen::VectorXd::Zero(master_joint_init_pos_.size());
    master_state_.stamp = get_clock()->now();

    slave_state_.positions = Eigen::VectorXd::Zero(slave_joint_names_.size());
    slave_state_.velocities = Eigen::VectorXd::Zero(slave_joint_names_.size());
    slave_state_.stamp = get_clock()->now();

    RCLCPP_INFO(
        get_logger(),
        "Using master topic: %s, slave state topic: %s, slave trajectory topic: %s, publish rate: %.2f Hz, joint_limits: %s",
        master_arm_state_topic_.c_str(),
        slave_arm_state_topic_.c_str(),
        slave_arm_trajectory_topic_.c_str(),
        publish_rate_,
        joint_limits_.empty() ? "none" : "loaded");

    master_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        master_arm_state_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&RMCustomController::handle_master_state, this, std::placeholders::_1));

    slave_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        slave_arm_state_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&RMCustomController::handle_slave_state, this, std::placeholders::_1));

    traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        slave_arm_trajectory_topic_, rclcpp::QoS(10));

    publish_toggle_srv_ = create_service<std_srvs::srv::SetBool>(
        publish_command_change_service_,
        [this](
            const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
            std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
            auto_publish_command_ = request->data;

            if(!auto_publish_command_){
                joint_cmd_rolling_window_.clear();
                RCLCPP_DEBUG(get_logger(), "Cleared joint command rolling window.");
            }

            response->success = true;
            response->message =
                auto_publish_command_ ? "auto publish enabled" : "auto publish disabled";
            RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
        });

    publish_toggle_sub_ = create_subscription<std_msgs::msg::Bool>(
        publish_command_change_service_,
        10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            auto_publish_command_ = msg->data;

            if(!auto_publish_command_){
                joint_cmd_rolling_window_.clear();
                RCLCPP_DEBUG(get_logger(), "Cleared joint command rolling window.");
            }

            RCLCPP_INFO(
                get_logger(),
                "Publish command toggled via topic to: %s",
                auto_publish_command_ ? "enabled" : "disabled");
        });

    publish_period_ = 1.0 / publish_rate_;
    timer_ = create_wall_timer(
        std::chrono::duration<double>(publish_period_),
        std::bind(&RMCustomController::timer_cb, this));

    set_disable_restore_trajectory_srv_ = create_service<std_srvs::srv::SetBool>(
        "~/set_disable_restore_trajectory",
        [this](
            const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
            std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
            disable_restore_trajectory_ = request->data;
            response->success = true;
            response->message = disable_restore_trajectory_ ? "restore trajectory disabled" : "restore trajectory enabled";
            RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
        });

    is_following_pub_ = create_publisher<std_msgs::msg::Bool>("~/is_following", 10);

    // debug init

    follow_state_pub_ = create_publisher<std_msgs::msg::Int8>("~/follow_state", 10);

    RCLCPP_INFO(get_logger(), "RMCustomController initialized");
}

void RMCustomController::load_parameters()
{
    // 使用 generate_parameter_library 生成的监听器获取参数。
    try {
        param_listener_ = std::make_shared<rm_custom_controller::ParamListener>(
            get_node_parameters_interface());
        params_ = param_listener_->get_params();
    } catch (const std::exception & e) {
        throw std::runtime_error(std::string("failed to init/get parameters: ") + e.what());
    }

    publish_rate_ = params_.trajectory_publish_rate;
    master_arm_state_topic_ = params_.master_arm_state_topic;
    slave_arm_state_topic_ = params_.slave_arm_state_topic;
    slave_arm_trajectory_topic_ = params_.slave_arm_trajectory_topic;
    slave_arm_description_param_ = params_.slave_arm_description_param;
    master_joint_names_ = params_.master_joint_names;
    slave_joint_names_ = params_.slave_joint_names;
    master_joint_init_pos_ = Eigen::VectorXd::Map(params_.master_joint_init_pos.data(), params_.master_joint_init_pos.size());
    publish_command_change_service_ = params_.publish_command_change_service;
    auto_publish_command_ = params_.auto_publish_command;
    master_state_timeout_ = params_.master_state_timeout;
    slave_state_timeout_ = params_.slave_state_timeout;
    max_latency_ = params_.max_latency;

    // Initialize slave_max_positions_ / slave_min_positions_
    if(params_.slave_joints_max_pos.size() == slave_joint_names_.size()){
        slave_max_positions_ = Eigen::VectorXd::Map(
            params_.slave_joints_max_pos.data(), params_.slave_joints_max_pos.size());
    } else {
        slave_max_positions_ = Eigen::VectorXd::Constant(
            slave_joint_names_.size(), std::numeric_limits<double>::infinity());
    }

    if(params_.slave_joints_min_pos.size() == slave_joint_names_.size()){
        slave_min_positions_ = Eigen::VectorXd::Map(
            params_.slave_joints_min_pos.data(), params_.slave_joints_min_pos.size());
    } else {
        slave_min_positions_ = Eigen::VectorXd::Constant(
            slave_joint_names_.size(), -std::numeric_limits<double>::infinity());
    }

    // gap_thresholds: empty -> 0.01 fill; size 1 -> broadcast; size == joints -> use.
    std::vector<double> gap_raw = params_.gap_thresholds;
    const size_t joint_num = master_joint_names_.size();
    if (gap_raw.empty()) {
        gap_thresholds_ = Eigen::VectorXd::Constant(joint_num, 0.01);
    } else if (gap_raw.size() == 1) {
        gap_thresholds_ = Eigen::VectorXd::Constant(joint_num, gap_raw[0]);
    } else if (gap_raw.size() == joint_num) {
        gap_thresholds_ = Eigen::VectorXd::Map(gap_raw.data(), gap_raw.size());
    } else {
        throw std::runtime_error(
            "gap_thresholds size invalid, expect 0/1/joint_num");
    }

    if (publish_rate_ <= 0.0) {
        throw std::runtime_error("trajectory_publish_rate must be > 0");
    }
    if (master_arm_state_topic_.empty()) {
        throw std::runtime_error("master_arm_state_topic must not be empty");
    }
    if (slave_arm_state_topic_.empty()) {
        throw std::runtime_error("slave_arm_state_topic must not be empty");
    }
    if (slave_arm_trajectory_topic_.empty()) {
        throw std::runtime_error("slave_arm_trajectory_topic must not be empty");
    }
    if (master_joint_names_.empty() || slave_joint_names_.empty()) {
        throw std::runtime_error("master_joint_names and slave_joint_names must be set");
    }
    if (master_joint_names_.size() != slave_joint_names_.size()) {
        throw std::runtime_error("master_joint_names size must equal slave_joint_names size");
    }
    if (master_joint_init_pos_.size() == 0) {
        master_joint_init_pos_ = Eigen::VectorXd::Zero(master_joint_names_.size());
    }
    if (static_cast<size_t>(master_joint_init_pos_.size()) != master_joint_names_.size()) {
        throw std::runtime_error("master_joint_init_pos length must match master_joint_names");
    }
    (void)slave_arm_description_param_;

    auto vec_to_string = [](const auto & vec) {
        std::ostringstream oss;
        const auto sz = static_cast<size_t>(vec.size());
        oss << "[";
        for (size_t i = 0; i < sz; ++i) {
            oss << vec[i];
            if (i + 1 < sz) {
                oss << ", ";
            }
        }
        oss << "]";
        return oss.str();
    };

    // 填充 mutation_thresholds_
    if(params_.mutation_thresholds.empty()){
        mutation_thresholds_ = Eigen::VectorXd::Constant(
            master_joint_names_.size(), 1e9);
        disable_restore_trajectory_ = true;
    } else if (params_.mutation_thresholds.size() == 1) {
        mutation_thresholds_ = Eigen::VectorXd::Constant(
            master_joint_names_.size(), params_.mutation_thresholds[0]);
    } else if (params_.mutation_thresholds.size() == master_joint_names_.size()) {
        mutation_thresholds_ = Eigen::VectorXd::Map(
            params_.mutation_thresholds.data(), params_.mutation_thresholds.size());
    } else {
        throw std::runtime_error(
            "mutation_thresholds size invalid, expect 0/1/joint_num");
    }

    if (disable_restore_trajectory_) {
        RCLCPP_INFO(
            get_logger(),
            "mutation_thresholds is empty, restore trajectory disabled");
    }
    else{
        RCLCPP_INFO(
            get_logger(),
            "mutation_thresholds set, restore trajectory enabled");
        auto mutation_str = vec_to_string(mutation_thresholds_);
        RCLCPP_INFO(get_logger(), "  mutation_thresholds=%s", mutation_str.c_str());
    }

    const std::string master_names_str = vec_to_string(master_joint_names_);
    const std::string slave_names_str = vec_to_string(slave_joint_names_);
    const std::string master_init_str = vec_to_string(master_joint_init_pos_);

    RCLCPP_INFO(get_logger(), "Parameters loaded:");
    RCLCPP_INFO(get_logger(), "  publish_rate=%.3f", publish_rate_);
    RCLCPP_INFO(get_logger(), "  master_state_topic=%s", master_arm_state_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  slave_state_topic=%s", slave_arm_state_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  slave_traj_topic=%s", slave_arm_trajectory_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  slave_arm_description_param=%s", slave_arm_description_param_.c_str());
    RCLCPP_INFO(get_logger(), "  master_joint_names=%s", master_names_str.c_str());
    RCLCPP_INFO(get_logger(), "  slave_joint_names=%s", slave_names_str.c_str());
    RCLCPP_INFO(get_logger(), "  master_joint_init_pos=%s", master_init_str.c_str());
    RCLCPP_INFO(get_logger(), "  joint_limits_path=%s", params_.joint_limits_path.c_str());
    RCLCPP_INFO(get_logger(), "  publish_command_change_service=%s", publish_command_change_service_.c_str());
    RCLCPP_INFO(get_logger(), "  auto_publish_command=%s", auto_publish_command_ ? "true" : "false");
    RCLCPP_INFO(get_logger(), "  master_state_timeout=%.3f", master_state_timeout_);
    RCLCPP_INFO(get_logger(), "  slave_state_timeout=%.3f", slave_state_timeout_);
    RCLCPP_INFO(get_logger(), "  max_latency=%.3f", max_latency_);
    auto gap_str = vec_to_string(gap_thresholds_);
    RCLCPP_INFO(get_logger(), "  gap_thresholds=%s", gap_str.c_str());
}

void RMCustomController::load_joint_limits()
{
    // Parse MoveIt 风格的关节限速/限位文件，缺省视为无限制。
    const std::string path = params_.joint_limits_path;
    if (path.empty()) {
        RCLCPP_WARN(get_logger(), "joint_limits_path is empty, velocity/acceleration limits disabled");
        return;
    }

    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "Failed to load joint limits file '%s': %s", path.c_str(), e.what());
        return;
    }

    if (!root["joint_limits"]) {
        RCLCPP_WARN(get_logger(), "joint_limits not found in %s", path.c_str());
        return;
    }

    const YAML::Node limits = root["joint_limits"];
    for (const auto & name : slave_joint_names_) {
        JointLimit jl;
        if (limits[name]) {
            const YAML::Node jn = limits[name];
            if (jn["has_velocity_limits"] && jn["has_velocity_limits"].as<bool>()) {
                jl.has_velocity = true;
                if (jn["max_velocity"]) {
                    jl.max_velocity = jn["max_velocity"].as<double>();
                } else {
                    RCLCPP_WARN(
                        get_logger(), "Joint %s has_velocity_limits but no max_velocity", name.c_str());
                }
            }
            if (jn["has_acceleration_limits"] && jn["has_acceleration_limits"].as<bool>()) {
                jl.has_acceleration = true;
                if (jn["max_acceleration"]) {
                    jl.max_acceleration = jn["max_acceleration"].as<double>();
                } else {
                    RCLCPP_WARN(
                        get_logger(),
                        "Joint %s has_acceleration_limits but no max_acceleration",
                        name.c_str());
                }
            }
            if (jn["min_position"] || jn["max_position"]) {
                jl.has_position = true;
                jl.min_position = jn["min_position"]
                                      ? jn["min_position"].as<double>()
                                      : -std::numeric_limits<double>::infinity();
                jl.max_position = jn["max_position"]
                                      ? jn["max_position"].as<double>()
                                      : std::numeric_limits<double>::infinity();
            }
        }
        joint_limits_.emplace(name, jl);
    }

    if (joint_limits_.empty()) {
        RCLCPP_INFO(get_logger(), "Joint limits: none (empty map)");
        return;
    }

    std::ostringstream oss;
    oss << "Joint limits loaded:\n";
    for (const auto & kv : joint_limits_) {
        const auto & jl = kv.second;
        oss << " - " << kv.first << ": "
            << "vel=";
        if (jl.has_velocity) {
            oss << jl.max_velocity;
        } else {
            oss << "disabled";
        }
        oss << ", acc=";
        if (jl.has_acceleration) {
            oss << jl.max_acceleration;
        } else {
            oss << "disabled";
        }
        oss << ", pos=";
        if (jl.has_position) {
            oss << "[" << jl.min_position << ", " << jl.max_position << "]";
        } else {
            oss << "disabled";
        }
        oss << "\n";
    }
    RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
}

void RMCustomController::handle_master_state(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    remap_state(msg, master_index_map_, master_state_, master_joint_names_, "master", slave_max_positions_, slave_min_positions_);
    master_state_received_ = true;
}

void RMCustomController::handle_slave_state(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    remap_state(msg, slave_index_map_, slave_state_, slave_joint_names_, "slave");
    slave_state_received_ = true;
}

bool RMCustomController::remap_state(
    const sensor_msgs::msg::JointState::SharedPtr & msg,
    const std::unordered_map<std::string, int> & index_map,
    BufferedState & target,
    const std::vector<std::string> & ordered_names,
    const std::string & role,
    const Eigen::VectorXd & position_limits_max,
    const Eigen::VectorXd & position_limits_min)
{
    target.positions = Eigen::VectorXd::Zero(ordered_names.size());
    target.velocities = Eigen::VectorXd::Zero(ordered_names.size());
    target.stamp = msg->header.stamp;
    if (target.stamp.nanoseconds() == 0) {
        target.stamp = get_clock()->now();
    }

    for (size_t j = 0; j < msg->name.size(); ++j) {
        const auto it = index_map.find(msg->name[j]);
        if (it == index_map.end()) {
            continue;
        }
        const int idx = it->second;
        if (idx < 0 || static_cast<size_t>(idx) >= ordered_names.size()) {
            continue;
        }
        if (j >= msg->position.size()) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "%s joint %s missing position, using previous",
                role.c_str(),
                msg->name[j].c_str());
            continue;
        }
        // 检查位置限位
        double pos = msg->position[j];
        if(static_cast<size_t>(position_limits_max.size()) == ordered_names.size() &&
           static_cast<size_t>(position_limits_min.size()) == ordered_names.size()){
            if(pos > position_limits_max[idx]){
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "%s joint %s position %.3f exceeds max limit %.3f, clamped.",
                    role.c_str(),
                    msg->name[j].c_str(),
                    pos,
                    position_limits_max[idx]);
                pos = position_limits_max[idx];
            }
            if(pos < position_limits_min[idx]){
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "%s joint %s position %.3f below min limit %.3f, clamped.",
                    role.c_str(),
                    msg->name[j].c_str(),
                    pos,
                    position_limits_min[idx]);
                pos = position_limits_min[idx];
            }
        }
        target.positions[idx] = pos;
        if (!msg->velocity.empty() && j < msg->velocity.size()) {
            target.velocities[idx] = msg->velocity[j];
        }
    }
    return true;
}

std::vector<RMCustomController::BufferedState> RMCustomController::compute_trajectory(
    const BufferedState & current,
    const BufferedState & estimate_current,
    const BufferedState & target,
    double time_step
)
{
    // 检查时间
    if((estimate_current.stamp - target.stamp).seconds() >= max_latency_){
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Target stamp (%.3f) not after estimate_current stamp (%.3f) in %.3f seconds, no trajectory computed.",
            target.stamp.seconds(), estimate_current.stamp.seconds(), (estimate_current.stamp - target.stamp).seconds());
        return {};
    }
    // 检查deadband
    bool all_within_deadband = true;
    Eigen::VectorXd diffs = (target.positions - current.positions).cwiseAbs();
    const auto diffs_sz = static_cast<size_t>(diffs.size());
    for(size_t i = 0; i < diffs_sz; ++i){
        if(diffs[i] > gap_thresholds_[i]){
            all_within_deadband = false;
            break;
        }
    }
    if(all_within_deadband){
        RCLCPP_DEBUG_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "All joint position differences within deadband, no trajectory computed.");
        return {};
    }

    const auto joints_sz = static_cast<size_t>(estimate_current.positions.size());
    std::vector<JointTrajectory> joint_trajectories(joints_sz);
    // 每个轨迹转折点的时间戳
    std::vector<double> trajectory_time_points;
    // 最终轨迹
    std::vector<BufferedState> trajectory;

    for(size_t i = 0; i < joints_sz; ++i){
        double est_curr_pos = estimate_current.positions[i];
        double est_curr_vel = estimate_current.velocities[i];
        // const double & curr_vel = current.velocities[i];
        const double & curr_pos = current.positions[i];
        double target_pos = target.positions[i];

        double max_vel = std::numeric_limits<double>::infinity();
        double max_acc = std::numeric_limits<double>::infinity();
        const auto jl_it = joint_limits_.find(slave_joint_names_[i]);
        if(jl_it != joint_limits_.end()){
            const JointLimit & jl = jl_it->second;
            if(jl.has_velocity){
                max_vel = jl.max_velocity;
            }
            if(jl.has_acceleration){
                max_acc = jl.max_acceleration;
            }
        }

        if(std::abs(curr_pos - target_pos) > gap_thresholds_[i]){
            joint_trajectories[i] = calculate_trajectory(
                est_curr_pos,
                est_curr_vel,
                target_pos,
                max_vel,
                max_acc,
                gap_thresholds_[i]);
        }
        else{
            joint_trajectories[i] = JointTrajectory(); // 空轨迹
        }

    }

    // 取出所有关节轨迹中的时间点，合并为统一的时间序列
    for(const auto & jt : joint_trajectories){
        for(const auto & pt : jt.points){
            trajectory_time_points.push_back(pt.time_from_start);
        }
    }
    // 按时间排序并去重
    std::sort(trajectory_time_points.begin(), trajectory_time_points.end());
    auto last = std::unique(trajectory_time_points.begin(), trajectory_time_points.end());
    trajectory_time_points.erase(last, trajectory_time_points.end());
    
    // 生成最终轨迹
    for(const auto & t : trajectory_time_points){
        // 只生成到指定时间步长
        if(time_step >= 0 && t > time_step){
            break;
        }
        BufferedState state(joints_sz);
        state.stamp = rclcpp::Time(estimate_current.stamp) + rclcpp::Duration::from_seconds(t);
        // 输出这里的时间
        // RCLCPP_INFO(
        //     get_logger(),
        //     "Computed trajectory point at time_from_start %.3f s (absolute time %.3f s)",
        //     t,
        //     state.stamp.seconds()
        // );
        for(size_t j = 0; j < joints_sz; ++j){
            const JointTrajectory & jt = joint_trajectories[j];
            std::optional<JointTimePoint> pt = jt.get_time_point_state(t);
            if(!pt.has_value()){
                state.positions[j] = target.positions[j];
                state.velocities[j] = 0.0;
            }
            else{
                state.positions[j] = pt->position;
                state.velocities[j] = pt->velocity;
            }
        }
        trajectory.push_back(state);
    }

    return trajectory;

}

trajectory_msgs::msg::JointTrajectory RMCustomController::build_trajectory_msg(
        const std::deque<BufferedState> & trajectory_states
    ) const{

    trajectory_msgs::msg::JointTrajectory traj_msg;
    traj_msg.joint_names = slave_joint_names_;
    traj_msg.header.stamp = trajectory_states.front().stamp;

    for(const auto & state : trajectory_states){
        trajectory_msgs::msg::JointTrajectoryPoint point;
        rclcpp::Duration time_from_start = state.stamp - traj_msg.header.stamp;
        point.time_from_start = time_from_start;
        for(size_t i = 0; i < slave_joint_names_.size(); ++i){
            point.positions.push_back(state.positions[i]);
            point.velocities.push_back(state.velocities[i]);
        }
        traj_msg.points.push_back(point);
    }

    return traj_msg;
}

RMCustomController::BufferedState RMCustomController::get_current_estimated_state(
    const std::deque<RMCustomController::BufferedState> & rolling_window,
    const rclcpp::Time & now
) const{

    BufferedState fallback(slave_joint_names_.size());
    fallback.stamp = now;

    if (rolling_window.empty()) {
        return fallback;
    }

    // 早于窗口起点
    if (now <= rolling_window.front().stamp) {
        return rolling_window.front();
    }
    // 晚于窗口末尾
    if (now >= rolling_window.back().stamp) {
        return rolling_window.back();
    }

    // 在窗口内，做线性插值
    for (size_t i = 1; i < rolling_window.size(); ++i) {
        const auto & prev = rolling_window[i - 1];
        const auto & next = rolling_window[i];
        if (now < next.stamp) {
            const double t0 = prev.stamp.seconds();
            const double t1 = next.stamp.seconds();
            const double tn = now.seconds();
            const double span = std::max(1e-9, t1 - t0);
            const double ratio = std::clamp((tn - t0) / span, 0.0, 1.0);

            BufferedState interp(prev.positions.size());
            interp.stamp = now;
            for (Eigen::Index k = 0; k < prev.positions.size(); ++k) {
                interp.positions[k] = prev.positions[k] + ratio * (next.positions[k] - prev.positions[k]);
                interp.velocities[k] = prev.velocities[k] + ratio * (next.velocities[k] - prev.velocities[k]);
            }
            return interp;
        }
    }

    return rolling_window.back();  // 理论不会到这里
}


trajectory_msgs::msg::JointTrajectory RMCustomController::construct_close_follow_trajectory(){

    trajectory_msgs::msg::JointTrajectory traj_msg;
    traj_msg.header.stamp = rclcpp::Time(0,0); // immediate
    traj_msg.joint_names = slave_joint_names_;
    traj_msg.points.clear();

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(0.0);

    for(size_t i = 0; i < slave_joint_names_.size(); ++i){
        point.positions.push_back(master_state_.positions[i]);
        point.velocities.push_back(0.0);
        // RCLCPP_INFO(
        //     get_logger(),
        //     "Close follow joint %s to position %.3f",
        //     slave_joint_names_[i].c_str(),
        //     master_state_.positions[i]);
    }
    traj_msg.points.push_back(point);

    return traj_msg;
}

std::optional<trajectory_msgs::msg::JointTrajectory> RMCustomController::construct_restore_trajectory(
    const rclcpp::Time & now
){


    trajectory_msgs::msg::JointTrajectory traj_msg;

    auto current_state = BufferedState(slave_joint_names_.size());
    auto target_state = master_state_;
    auto slave_state = slave_state_;

    // 更新 双端 队列
    // 前向更新
    while(!joint_cmd_rolling_window_.empty() && 
          (now - joint_cmd_rolling_window_.front().stamp).seconds() > max_latency_){
        // RCLCPP_INFO(
        //     get_logger(),
        //     "Removing outdated trajectory point at %.3f s, dis to now %.3f s > max_latency_ %.3f s",
        //     joint_cmd_rolling_window_.front().stamp.seconds(),
        //     (now - joint_cmd_rolling_window_.front().stamp).seconds(),
        //     max_latency_);
        joint_cmd_rolling_window_.pop_front();
    }
    while(!joint_cmd_rolling_window_.empty() &&
       now < joint_cmd_rolling_window_.back().stamp){
        joint_cmd_rolling_window_.pop_back();
    }

    if(!joint_cmd_rolling_window_.empty()){
        current_state = get_current_estimated_state(
            joint_cmd_rolling_window_, now);
    } else {
        if(get_slave_state_timeout(now)){
            // 从从臂状态获取当前状态
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Slave state timeout, using last known slave state as current state.");
            return std::nullopt;
        }
        // RCLCPP_INFO(
        //     get_logger(),"Using slave state as current state."
        // );

        current_state.positions = slave_state_.positions;
        current_state.velocities = slave_state_.velocities;
        current_state.stamp = slave_state_.stamp;
    }

    // 计算轨迹点
    auto trajectory = compute_trajectory(slave_state, current_state, target_state, -1);

    // 如果 trajectory 轨迹为空，则说明没有新的轨迹点生成
    if(trajectory.empty()){
        RCLCPP_DEBUG_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "No new trajectory points computed, skipping publish.");
        return std::nullopt;
    }

    // 拼接轨迹到滚动窗口
    for(const auto & state : trajectory){
        // 如果滚动窗口不为空，且新点时间不晚于最后一个点，则跳过
        if(!joint_cmd_rolling_window_.empty() &&
           state.stamp <= joint_cmd_rolling_window_.back().stamp){
            continue;
        }
        joint_cmd_rolling_window_.push_back(state);
    }


    // 得到轨迹
    traj_msg =
        build_trajectory_msg(joint_cmd_rolling_window_);

    // 发布轨迹
    if(traj_msg.points.empty()){
        RCLCPP_DEBUG_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "No trajectory points to publish.");
        return std::nullopt;
    }
    
    // 如果轨迹过时则不发送
    if(joint_cmd_rolling_window_.back().stamp < now){
        RCLCPP_DEBUG_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Computed trajectory is already past (last point at %.3f s, now %.3f s), not publishing.",
            joint_cmd_rolling_window_.back().stamp.seconds(),
            now.seconds());
        return std::nullopt;
    }

    return traj_msg;
}

bool RMCustomController::get_slave_state_timeout(const rclcpp::Time & now) const{
    return (now - slave_state_.stamp).seconds() > slave_state_timeout_;
}

bool RMCustomController::get_master_state_timeout(const rclcpp::Time & now) const{
    return (now - master_state_.stamp).seconds() > master_state_timeout_;
}

RMCustomController::FollowState RMCustomController::update_follow_state(const rclcpp::Time & now){

    if(disable_restore_trajectory_){
        follow_state_ = FollowState::CLOSE_FOLLOW;
        return FollowState::CLOSE_FOLLOW;
    }

    // 检查时效
    if(get_master_state_timeout(now) || get_slave_state_timeout(now)){
        RCLCPP_DEBUG_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "State timeout detected, staying in CLOSE_FOLLOW mode.");
        follow_state_ = FollowState::CLOSE_FOLLOW;
        joint_cmd_rolling_window_.clear();
        return FollowState::CLOSE_FOLLOW;
    }

    FollowState now_state = FollowState::CLOSE_FOLLOW;

    bool all_in_threshold = true;

    for(size_t i = 0; i < master_joint_names_.size(); ++i){
        const double diff = std::abs(master_state_.positions[i] - slave_state_.positions[i]);
        if(diff > mutation_thresholds_[i]){
            all_in_threshold = false;
            break;
        }
    }

    if(!all_in_threshold && follow_state_ == FollowState::CLOSE_FOLLOW){
        now_state = FollowState::RESTORE_TRAJECTORY;
    }
    else if(all_in_threshold && follow_state_ == FollowState::RESTORE_TRAJECTORY){
        // 检查 gap_thresholds
        bool all_within_deadband = true;
        for(size_t i = 0; i < master_joint_names_.size(); ++i){
            const double diff = std::abs(master_state_.positions[i] - slave_state_.positions[i]);
            if(diff > gap_thresholds_[i]){
                all_within_deadband = false;
                break;
            }
        }

        if(all_within_deadband){
            now_state = FollowState::CLOSE_FOLLOW;
        }
        else{
            now_state = FollowState::RESTORE_TRAJECTORY;
        }
    }
    else{
        now_state = follow_state_;
    }

    if(follow_state_ == FollowState::CLOSE_FOLLOW &&
       now_state == FollowState::RESTORE_TRAJECTORY){
        RCLCPP_DEBUG(
            get_logger(),
            "Switching to RESTORE_TRAJECTORY mode due to joint mutation detected.");
        // 清空滚动窗口
        joint_cmd_rolling_window_.clear();
    }
    else if(follow_state_ == FollowState::RESTORE_TRAJECTORY &&
            now_state == FollowState::CLOSE_FOLLOW){
        RCLCPP_DEBUG(
            get_logger(),
            "Switching to CLOSE_FOLLOW mode as all joints within mutation thresholds.");
        // 清空滚动窗口
        joint_cmd_rolling_window_.clear();
    }

    return follow_state_ = now_state;
}


void RMCustomController::timer_cb()
{


    const rclcpp::Time now = get_clock()->now();

    if (!auto_publish_command_) {
        RCLCPP_DEBUG_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "auto_publish_command disabled, skipping timer");
        is_following_pub_->publish(std_msgs::msg::Bool().set__data(false));
        return;
    }
    else{
        is_following_pub_->publish(std_msgs::msg::Bool().set__data(true));
    }

    // 检查主从臂机器人状态是否超时
    const bool master_state_timeout = get_master_state_timeout(now);
    const bool slave_state_timeout = get_slave_state_timeout(now);
    
    if (master_state_timeout) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "master state timeout (last received %.3f s ago) no trajectory will be computed",
            (now - master_state_.stamp).seconds());
        // joint_cmd_rolling_window_.clear();
        return ;
    }
    if (slave_state_timeout) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "slave state timeout (last received %.3f s ago) no trajectory will be computed",
            (now - slave_state_.stamp).seconds());
        return ;
    }

    if (!master_state_received_) {
        // 没有新的命令到达则退出
        return;
    }
    master_state_received_ = false;
    slave_state_received_ = false;

    const auto follow_state = update_follow_state(now);

    // pub follow state for debug
    {
        std_msgs::msg::Int8 msg;
        msg.data = static_cast<int8_t>(follow_state);
        follow_state_pub_->publish(msg);
    }

    if(follow_state == FollowState::RESTORE_TRAJECTORY){
        auto restore_trajectory = construct_restore_trajectory(now);
        if(restore_trajectory){
            traj_pub_->publish(*restore_trajectory);
        }
        return;
    }
    else if(follow_state == FollowState::CLOSE_FOLLOW){
        traj_pub_->publish(construct_close_follow_trajectory());
    }

}

}  // namespace rm_custom_controller

RCLCPP_COMPONENTS_REGISTER_NODE(rm_custom_controller::RMCustomController)
