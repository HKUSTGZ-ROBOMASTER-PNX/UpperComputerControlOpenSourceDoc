// Copyright 2026 pnx
// Licensed under the MIT License.

#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "rm26_energy_unit_pap/rm26_energy_unit_pap_parameters.hpp"

namespace rm26_energy_unit_pap
{

struct LoadedTrajectory
{
    trajectory_msgs::msg::JointTrajectory trajectory;
    double duration_sec{0.0};
};

LoadedTrajectory loadTrajectoryFromYamlFile(const std::filesystem::path & path);

class Rm26EnergyUnitPap : public rclcpp::Node
{
public:
    explicit Rm26EnergyUnitPap(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    using Trigger = std_srvs::srv::Trigger;

    struct PipelineResult
    {
        bool success;
        std::string message;
    };

    struct NamedTrajectory
    {
        std::string stage_name;
        std::string file_path;
        trajectory_msgs::msg::JointTrajectory trajectory;
        double duration_sec{0.0};
    };

    void validateParameters() const;
    void loadTrajectories();
    bool tryAcquireExecutionSlot();
    void releaseExecutionSlot();
    void handleInterrupt(const std_msgs::msg::Bool::SharedPtr msg);
    void handleJointState(const sensor_msgs::msg::JointState::SharedPtr msg);
    bool isInterruptRequested() const;
    PipelineResult makeInterruptResult(const std::string & stage_name) const;

    void handleStoreEnergyUnit(
        const std::shared_ptr<Trigger::Request> request,
        std::shared_ptr<Trigger::Response> response);
    void handleTakeEnergyUnit(
        const std::shared_ptr<Trigger::Request> request,
        std::shared_ptr<Trigger::Response> response);

    PipelineResult executeStorePipeline();
    PipelineResult executeTakePipeline();
    PipelineResult executeStep(
        const char * pipeline_name,
        std::size_t step_index,
        std::size_t total_steps,
        const std::string & step_name,
        const std::function<PipelineResult()> & step_fn);
    PipelineResult publishAndWaitTrajectory(
        const NamedTrajectory & trajectory,
        const std::string & stage_name);
    PipelineResult publishInterpolationBeforeTrajectory(
        const NamedTrajectory & target_trajectory,
        const std::string & stage_name);
    bool waitForCurrentJointPositions(
        const std::vector<std::string> & joint_names,
        std::vector<double> & positions,
        std::string & reason) const;
    bool tryGetLatestJointPositions(
        const std::vector<std::string> & joint_names,
        std::vector<double> & positions,
        std::string & reason) const;
    bool buildInterpolationTrajectory(
        const NamedTrajectory & target_trajectory,
        const std::vector<double> & current_positions,
        const std::string & stage_name,
        NamedTrajectory & interpolation_trajectory,
        std::string & reason) const;
    PipelineResult waitForSeconds(
        double seconds, 
        const std::string & stage_name,
        const std::function<void()> & wait_fn = [](){}
    ) const;
    PipelineResult publishGripperBoolCommand(
        const rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr & publisher,
        const std::string & topic_name,
        const std::string & stage_name) const;

    std::shared_ptr<rm26_energy_unit_pap::ParamListener> param_listener_;
    rm26_energy_unit_pap::Params params_;

    rclcpp::CallbackGroup::SharedPtr callback_group_;

    rclcpp::Service<Trigger>::SharedPtr store_pipeline_service_;
    rclcpp::Service<Trigger>::SharedPtr take_pipeline_service_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr interrupt_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;

    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr open_gripper_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr close_gripper_publisher_;

    NamedTrajectory move_to_energy_unit_trajectory_;
    NamedTrajectory take_out_energy_unit_trajectory_;
    NamedTrajectory place_energy_unit_trajectory_;
    NamedTrajectory restore_trajectory_;

    mutable std::mutex execution_state_mutex_;
    bool execution_slot_taken_{false};
    std::atomic<bool> interrupt_requested_{false};

    mutable std::mutex joint_state_mutex_;
    sensor_msgs::msg::JointState latest_joint_state_;
    std::chrono::steady_clock::time_point latest_joint_state_receive_time_{};
    bool has_latest_joint_state_{false};
};

}  // namespace rm26_energy_unit_pap
