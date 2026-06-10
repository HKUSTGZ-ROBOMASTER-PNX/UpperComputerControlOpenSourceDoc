#ifndef RM_CUSTOM_IK_CONTROLLER__RM_CUSTOM_IK_CONTROLLER_HPP_
#define RM_CUSTOM_IK_CONTROLLER__RM_CUSTOM_IK_CONTROLLER_HPP_

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>

#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

#include "moveit/robot_model_loader/robot_model_loader.hpp"
#include "moveit/robot_state/robot_state.hpp"

#include "rm_custom_ik_controller/pose_compare.hpp"
#include "rm_custom_ik_controller/rm_custom_ik_controller_parameters.hpp"

namespace rm_custom_ik_controller
{

// 职责说明：
// 1) 采样 TF 目标位姿（base_frame_ -> target_frame_）；
// 2) 使用 MoveIt 在 move_group_name_ 上求解 IK；
// 3) 向配置的控制器话题发布 JointTrajectory；
// 4) 通过 joint_state_mutex_ 保护关节状态并发访问。
class RmCustomIkController : public rclcpp::Node
{
public:
    explicit RmCustomIkController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    // 一次 MoveIt 初始化流程中的 tip/ik_tip 解析结果。
    struct TipIkContext
    {
        // 业务末端：用于目标跟踪的配置/自动选择 tip_link。
        std::string tip_link{};
        // IK 末端：可传入 RobotState::setFromIK(..., ik_tip_link, ...) 的 link。
        std::string ik_tip_link{};
        // 静态变换 T_ik_tip_tip：ik_tip_link 到 tip_link 的固定变换。
        Eigen::Isometry3d ik_tip_to_tip_link{Eigen::Isometry3d::Identity()};
        // 链路 [ik_tip_link ... tip_link]（含两端），用于诊断日志。
        std::vector<std::string> ik_chain_links{};
        // 当前 group 在 SRDF 中声明的末端候选 tips。
        std::vector<std::string> eef_tips{};
    };

    void load_parameters();
    // 成功返回 true 后的后置条件：
    // - moveit_initialized_ == true
    // - robot_model_ 与 joint_model_group_ 有效
    // - ik_tip_link_/tip_link_/ik_tip_to_tip_link_ 已解析完成，可用于 solve_ik()
    bool init_moveit();

    void schedule_moveit_retry(const rclcpp::Time & now);
    void reset_moveit_retry(const rclcpp::Time & now);

    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void timer_callback();

    bool lookup_target_pose(geometry_msgs::msg::Pose & target_pose, rclcpp::Time & stamp);
    bool solve_ik(const geometry_msgs::msg::Pose & target_pose, std::vector<double> & joint_positions);
    // 将业务目标 T_base_tip 转成 IK 目标 T_base_ik_tip：
    // T_base_ik_tip = T_base_tip * inverse(T_ik_tip_tip)。
    // 以下情况返回 false：
    // - 输入位姿存在非有限值（NaN/Inf）
    // - 四元数范数为 0 或非法
    // - 变换后的矩阵存在非有限值
    bool build_ik_target_pose(
        const geometry_msgs::msg::Pose & tip_target_pose,
        geometry_msgs::msg::Pose & ik_tip_target_pose) const;
    // 一次性完成 tip 选择与 IK 上下文解析。
    // tip 选择优先级：配置 tip_link > SRDF 唯一 tip > group 尾链路回退。
    // 成功时 context 内包含已校验的 tip/ik_tip 与预计算偏移。
    bool resolve_tip_ik_context(TipIkContext & context, std::string & error_message) const;
    // 基于业务 tip 解析 IK tip 与静态偏移。
    // 规则：当 tip 不在 group 内时，只允许沿 fixed-joint 向上回溯到最近的 group 内祖先；
    // 若链路上出现非 fixed 关节则失败。
    bool resolve_ik_tip_link_and_offset(
        const std::string & resolved_tip_link,
        std::string & resolved_ik_tip_link,
        Eigen::Isometry3d & ik_tip_to_tip_link,
        std::vector<std::string> & chain_links,
        std::string & error_message) const;

    bool has_complete_joint_seed(std::vector<std::string> & missing_joint_names) const;
    bool is_target_redundant(const geometry_msgs::msg::Pose & target_pose, const rclcpp::Time & target_stamp) const;
    bool get_jump_reference_positions(std::vector<double> & reference_positions) const;
    void apply_jump_protection(std::vector<double> & target_joints);
    bool validate_joint_positions(const std::vector<double> & joint_positions) const;
    bool should_publish(const std::vector<double> & joint_positions);

    trajectory_msgs::msg::JointTrajectory build_trajectory(
        const std::vector<double> & joint_positions) const;
    trajectory_msgs::msg::JointTrajectory build_single_point_trajectory(
        const std::vector<double> & joint_positions) const;

    std::shared_ptr<ParamListener> param_listener_;
    Params params_;

    std::string base_frame_;
    std::string target_frame_;
    std::string move_group_name_;
    std::string configured_tip_link_;
    std::string tip_link_;
    std::string ik_tip_link_;
    std::string joint_state_topic_;
    std::string trajectory_topic_;
    std::string publish_loop_toggle_service_;
    std::string jump_protection_toggle_topic_;
    std::string robot_description_param_;
    std::string trajectory_mode_name_;

    double publish_rate_{20.0};
    double publish_period_{0.05};
    double trajectory_duration_{0.3};
    double ik_timeout_{0.005};
    double tf_lookup_timeout_{0.01};
    double joint_delta_threshold_{1e-3};
    double target_pose_position_threshold_{1e-4};
    double target_pose_orientation_threshold_{1e-3};
    int ik_attempts_{2};
    bool suppress_duplicate_target_stamp_{false};
    bool disable_redundant_target_check_{false};
    bool enable_random_ik_seed_retry_{true};
    double jump_protection_max_delta_{0.2};
    std::atomic<bool> enable_jump_protection_{true};
    std::atomic<bool> enable_publish_loop_{false};

    double moveit_init_retry_initial_{1.0};
    double moveit_init_retry_max_{5.0};

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr jump_protection_toggle_sub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_pub_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr publish_loop_toggle_srv_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    bool moveit_initialized_{false};
    int moveit_init_failure_count_{0};
    rclcpp::Time next_moveit_init_time_{0, 0, RCL_ROS_TIME};

    robot_model_loader::RobotModelLoaderPtr robot_model_loader_;
    moveit::core::RobotModelPtr robot_model_;
    const moveit::core::JointModelGroup * joint_model_group_{nullptr};
    std::vector<std::string> joint_names_;
    Eigen::Isometry3d ik_tip_to_tip_link_{Eigen::Isometry3d::Identity()};

    mutable std::mutex joint_state_mutex_;
    std::unordered_map<std::string, double> latest_joint_positions_;
    bool has_joint_state_{false};

    std::vector<double> last_published_positions_;
    bool has_last_published_{false};

    geometry_msgs::msg::Pose last_target_pose_;
    bool has_last_target_pose_{false};

    rclcpp::Time last_target_stamp_{0, 0, RCL_ROS_TIME};
    bool has_last_target_stamp_{false};
};

}  // namespace rm_custom_ik_controller

#endif  // RM_CUSTOM_IK_CONTROLLER__RM_CUSTOM_IK_CONTROLLER_HPP_
