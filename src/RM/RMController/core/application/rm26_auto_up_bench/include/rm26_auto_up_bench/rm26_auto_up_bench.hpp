// Copyright 2026 pnx
// Licensed under the MIT License.

#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/server.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "rm_message/srv/get_chassis_control_source_list.hpp"
#include "rm_message/srv/get_current_chassis_control_source.hpp"
#include "rm_message/srv/set_current_chassis_control_source.hpp"
#include "rm26_auto_up_bench/rm26_auto_up_bench_parameters.hpp"
#include "rm_controller_interface/action/auto_up_bench.hpp"

namespace rm26_auto_up_bench
{

class Rm26AutoUpBench : public rclcpp::Node
{
public:
    explicit Rm26AutoUpBench(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~Rm26AutoUpBench() override;

private:
    using Trigger = std_srvs::srv::Trigger;
    using AutoUpBench = rm_controller_interface::action::AutoUpBench;
    using GoalHandleAutoUpBench = rclcpp_action::ServerGoalHandle<AutoUpBench>;
    using GetChassisControlSourceList = rm_message::srv::GetChassisControlSourceList;
    using GetCurrentChassisControlSource = rm_message::srv::GetCurrentChassisControlSource;
    using SetCurrentChassisControlSource = rm_message::srv::SetCurrentChassisControlSource;

    enum class PipelineStatus
    {
        kSuccess,
        kFailure,
        kCanceled,
    };

    struct PipelineResult
    {
        PipelineStatus status;
        std::string message;
    };

    struct ExecutionContext
    {
        std::shared_ptr<GoalHandleAutoUpBench> goal_handle;

        bool is_action() const
        {
            return static_cast<bool>(goal_handle);
        }
    };

    struct ChassisControlSourceContext
    {
        std::string original_source;
        std::string target_source;
        bool switched{false};
    };

    void validateParameters() const;
    geometry_msgs::msg::Twist makeTwistMessage(const std::vector<double> & values) const;
    geometry_msgs::msg::TwistStamped makeTwistStampedMessage(
        const geometry_msgs::msg::Twist & twist) const;
    void publishZeroTwist();
    bool tryAcquireExecutionSlot();
    void releaseExecutionSlot();
    void joinActionExecutionThread();
    bool isCancelRequested(const ExecutionContext & context) const;
    void updateCurrentActionStep(std::uint8_t step_index, const std::string & step_name);
    std::pair<std::uint8_t, std::string> currentActionStep() const;
    void publishActionFeedback(
        const ExecutionContext & context,
        std::uint8_t step_index,
        std::uint8_t total_steps,
        const std::string & step_name,
        const std::string & state);
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr getOrCreateBoolPublisher(
        const std::string & topic);

    void handleTrigger(
        const std::shared_ptr<Trigger::Request> request,
        std::shared_ptr<Trigger::Response> response);
    rclcpp_action::GoalResponse handleGoal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const AutoUpBench::Goal> goal);
    rclcpp_action::CancelResponse handleCancel(
        const std::shared_ptr<GoalHandleAutoUpBench> goal_handle);
    void handleAccepted(const std::shared_ptr<GoalHandleAutoUpBench> goal_handle);
    void executeAcceptedGoal(const std::shared_ptr<GoalHandleAutoUpBench> goal_handle);

    PipelineResult executePipeline(const ExecutionContext & context);
    PipelineResult executeMainPipeline(const ExecutionContext & context);
    PipelineResult executeStep(
        const ExecutionContext & context,
        std::uint8_t step_index,
        std::uint8_t total_steps,
        const std::string & step_name,
        const std::function<PipelineResult()> & step_fn);
    PipelineResult prepareChassisControlSource(
        const ExecutionContext & context,
        ChassisControlSourceContext & control_source_context);
    PipelineResult restoreChassisControlSource(
        const ExecutionContext & context,
        const ChassisControlSourceContext & control_source_context);
    PipelineResult getChassisControlSourceList(
        const ExecutionContext & context,
        std::vector<std::string> & sources);
    PipelineResult getCurrentChassisControlSource(
        const ExecutionContext & context,
        std::string & source,
        bool allow_action_cancel = true);
    PipelineResult waitForExpectedChassisControlSource(
        const ExecutionContext & context,
        const std::string & expected_source,
        const std::string & stage_name,
        std::string & observed_source);
    PipelineResult setCurrentChassisControlSource(
        const std::string & source,
        const ExecutionContext & context,
        const std::string & stage_name,
        std::string & current_source,
        bool allow_action_cancel = true);
    template<typename ServiceT>
    PipelineResult callService(
        const typename rclcpp::Client<ServiceT>::SharedPtr & client,
        const std::shared_ptr<typename ServiceT::Request> & request,
        double wait_for_service_timeout_sec,
        double response_timeout_sec,
        const ExecutionContext & context,
        const std::string & service_name,
        const std::string & operation_name,
        std::shared_ptr<typename ServiceT::Response> & response,
        bool allow_action_cancel = true);
    PipelineResult callArmSupportService(const ExecutionContext & context);
    PipelineResult waitWithCancel(
        double seconds,
        const ExecutionContext & context,
        const std::string & cancel_message);
    PipelineResult publishTwistForDuration(
        const geometry_msgs::msg::Twist & twist,
        double duration_sec,
        const ExecutionContext & context,
        const std::string & cancel_message);
    PipelineResult publishBoolTopics(const std::vector<std::string> & topics);

    std::shared_ptr<rm26_auto_up_bench::ParamListener> param_listener_;
    rm26_auto_up_bench::Params params_;

    rclcpp::CallbackGroup::SharedPtr callback_group_;

    rclcpp::Service<Trigger>::SharedPtr trigger_service_;
    rclcpp_action::Server<AutoUpBench>::SharedPtr action_server_;
    rclcpp::Client<Trigger>::SharedPtr arm_support_client_;
    rclcpp::Client<GetChassisControlSourceList>::SharedPtr get_chassis_control_source_list_client_;
    rclcpp::Client<GetCurrentChassisControlSource>::SharedPtr
        get_current_chassis_control_source_client_;
    rclcpp::Client<SetCurrentChassisControlSource>::SharedPtr
        set_current_chassis_control_source_client_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr chassis_twist_pub_;

    std::unordered_map<std::string, rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr>
    bool_publishers_;

    geometry_msgs::msg::Twist first_motion_twist_;
    geometry_msgs::msg::Twist second_motion_twist_;

    std::atomic<bool> execution_slot_taken_{false};

    mutable std::mutex action_thread_mutex_;
    std::thread action_execution_thread_;
    mutable std::mutex action_step_mutex_;
    std::uint8_t current_action_step_index_{0};
    std::string current_action_step_name_;
};

template<typename ServiceT>
Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::callService(
    const typename rclcpp::Client<ServiceT>::SharedPtr & client,
    const std::shared_ptr<typename ServiceT::Request> & request,
    double wait_for_service_timeout_sec,
    double response_timeout_sec,
    const ExecutionContext & context,
    const std::string & service_name,
    const std::string & operation_name,
    std::shared_ptr<typename ServiceT::Response> & response,
    bool allow_action_cancel)
{
    response.reset();

    const auto service_wait_deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(wait_for_service_timeout_sec));

    while (rclcpp::ok()) {
        if (client->wait_for_service(std::chrono::milliseconds(100))) {
            break;
        }

        if (allow_action_cancel && isCancelRequested(context)) {
            return {
                PipelineStatus::kCanceled,
                "Action canceled while waiting for " + operation_name + " availability"};
        }

        if (wait_for_service_timeout_sec == 0.0 ||
            std::chrono::steady_clock::now() >= service_wait_deadline)
        {
            return {
                PipelineStatus::kFailure,
                "Timed out waiting for " + operation_name + " '" + service_name + "'"};
        }
    }

    if (!rclcpp::ok()) {
        return {
            PipelineStatus::kFailure,
            "ROS shutdown while waiting for " + operation_name + " availability"};
    }

    auto future = client->async_send_request(request);
    const auto response_deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(response_timeout_sec));

    while (rclcpp::ok()) {
        if (future.wait_for(std::chrono::milliseconds(50)) == std::future_status::ready) {
            break;
        }

        if (allow_action_cancel && isCancelRequested(context)) {
            client->remove_pending_request(future);
            return {
                PipelineStatus::kCanceled,
                "Action canceled while waiting for " + operation_name + " response"};
        }

        if (response_timeout_sec == 0.0 ||
            std::chrono::steady_clock::now() >= response_deadline)
        {
            client->remove_pending_request(future);
            return {
                PipelineStatus::kFailure,
                "Timed out waiting for " + operation_name + " response from '" +
                service_name + "'"};
        }
    }

    if (!rclcpp::ok()) {
        client->remove_pending_request(future);
        return {
            PipelineStatus::kFailure,
            "ROS shutdown while waiting for " + operation_name + " response"};
    }

    response = future.get();
    if (!response) {
        return {
            PipelineStatus::kFailure,
            "Received null response from " + operation_name};
    }

    return {PipelineStatus::kSuccess, operation_name + " response received"};
}

}  // namespace rm26_auto_up_bench
