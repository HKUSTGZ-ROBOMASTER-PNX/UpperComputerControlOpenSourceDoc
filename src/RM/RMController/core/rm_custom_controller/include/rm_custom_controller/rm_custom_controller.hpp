#ifndef RM_CUSTOM_CONTROLLER__RM_CUSTOM_CONTROLLER_HPP_
#define RM_CUSTOM_CONTROLLER__RM_CUSTOM_CONTROLLER_HPP_

#pragma once

#include <string>
#include <unordered_map>
#include <vector>
#include <deque>
#include <optional>

#include "Eigen/Dense"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/bool.hpp"
#include "rm_custom_controller/rm_custom_controller_parameters.hpp"

namespace rm_custom_controller {

struct JointLimit {
    bool has_velocity{false};
    bool has_acceleration{false};
    bool has_position{false};

    double max_velocity{0.0};
    double max_acceleration{0.0};
    double min_position{0.0};
    double max_position{0.0};
};

struct JointTimePoint {
    double time_from_start;
    double velocity;
    double position;
};

struct JointTrajectory {
    std::vector<JointTimePoint> points;
    std::optional<JointTimePoint> get_time_point_state(double t) const{
        if(points.empty()){
            return {};
        }
        if(t <= points.front().time_from_start){
            return points.front();
        }
        if(t >= points.back().time_from_start){
            return points.back();
        }
        // 线性插值
        for(size_t i = 1; i < points.size(); ++i){
            if(t < points[i].time_from_start){
                const JointTimePoint & p0 = points[i - 1];
                const JointTimePoint & p1 = points[i];
                double ratio = (t - p0.time_from_start) / (p1.time_from_start - p0.time_from_start);
                double vel = p0.velocity + ratio * (p1.velocity - p0.velocity);
                double pos = p0.position + ratio * (p1.position - p0.position);
                return JointTimePoint{t, vel, pos};
            }
        }
        return points.back(); // should not reach here
    }
};

JointTrajectory calculate_trajectory(
    double current_pos,
    double current_vel,
    double target_pos,
    double max_vel,
    double max_acc,
    double gap_threshold
);

class RMCustomController : public rclcpp::Node {
public:
    RMCustomController();
    explicit RMCustomController(const rclcpp::NodeOptions & options);

private:
    struct BufferedState {
        rclcpp::Time stamp;
        Eigen::VectorXd positions;
        Eigen::VectorXd velocities;
        BufferedState(size_t size = 0)
            : positions(size), velocities(size) {}
    };

    enum class FollowState : int8_t {
        CLOSE_FOLLOW = 0,
        RESTORE_TRAJECTORY = 1
    };

    void load_parameters();
    void load_joint_limits();
    void handle_master_state(const sensor_msgs::msg::JointState::SharedPtr msg);
    void handle_slave_state(const sensor_msgs::msg::JointState::SharedPtr msg);
    void timer_cb();
    bool remap_state(
        const sensor_msgs::msg::JointState::SharedPtr & msg,
        const std::unordered_map<std::string, int> & index_map,
        BufferedState & target,
        const std::vector<std::string> & ordered_names,
        const std::string & role,
        const Eigen::VectorXd & position_limits_max = Eigen::VectorXd(0),
        const Eigen::VectorXd & position_limits_min = Eigen::VectorXd(0)
    );

    bool get_slave_state_timeout(const rclcpp::Time & now) const;
    bool get_master_state_timeout(const rclcpp::Time & now) const;

    // 计算从 current 到 target 的关节轨迹点序列，时间搓从 current.stamp 开始

    /**
     * \param current 当前关节状态
     * \param estimate_current 估计的当前关节状态（用于补偿延迟）
     * \param target 目标关节状态
     * \param 轨迹最长长度，单位秒小于等于0表示不限制
     * \return 关节状态序列
     */
    std::vector<BufferedState> compute_trajectory(
        const BufferedState & current,
        const BufferedState & estimate_current,
        const BufferedState & target,
        double time_step
    );

    trajectory_msgs::msg::JointTrajectory build_trajectory_msg(
        const std::deque<BufferedState> & trajectory_states
    ) const;

    BufferedState get_current_estimated_state(
        const std::deque<BufferedState> & rolling_window,
        const rclcpp::Time & now
    ) const;

    // 构建紧跟随轨迹，用于没有突变时
    trajectory_msgs::msg::JointTrajectory construct_close_follow_trajectory();

    // 检测到突变之后使用，用于规划一条平滑的轨迹。
    std::optional<trajectory_msgs::msg::JointTrajectory> construct_restore_trajectory(const rclcpp::Time & now);

    // 更新当前跟随状态
    FollowState update_follow_state(const rclcpp::Time & now);

    FollowState follow_state_{FollowState::CLOSE_FOLLOW};

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr master_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr slave_sub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr publish_toggle_srv_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr publish_toggle_sub_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_disable_restore_trajectory_srv_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr is_following_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::shared_ptr<rm_custom_controller::ParamListener> param_listener_;
    rm_custom_controller::Params params_;

    std::vector<std::string> master_joint_names_;
    std::vector<std::string> slave_joint_names_;
    std::unordered_map<std::string, int> master_index_map_;
    std::unordered_map<std::string, int> slave_index_map_;

    BufferedState master_state_;
    BufferedState slave_state_;
    bool master_state_received_{true};
    bool slave_state_received_{true};

    std::unordered_map<std::string, JointLimit> joint_limits_;

    std::string master_arm_state_topic_;
    std::string slave_arm_state_topic_;
    std::string slave_arm_trajectory_topic_;
    std::string slave_arm_description_param_;
    std::string publish_command_change_service_;
    Eigen::VectorXd master_joint_init_pos_;
    Eigen::VectorXd gap_thresholds_;
    Eigen::VectorXd mutation_thresholds_;
    Eigen::VectorXd slave_max_positions_;
    Eigen::VectorXd slave_min_positions_;
    bool disable_restore_trajectory_{false};

    double publish_rate_{50.0};
    double publish_period_{0.02};
    double max_latency_{0.1};
    double master_state_timeout_{0.5};
    double slave_state_timeout_{0.5};
    bool auto_publish_command_{true};

    std::deque<BufferedState> joint_cmd_rolling_window_;

    // debug

    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr follow_state_pub_;

};

}  // namespace rm_custom_controller

#endif  // RM_CUSTOM_CONTROLLER__RM_CUSTOM_CONTROLLER_HPP_
