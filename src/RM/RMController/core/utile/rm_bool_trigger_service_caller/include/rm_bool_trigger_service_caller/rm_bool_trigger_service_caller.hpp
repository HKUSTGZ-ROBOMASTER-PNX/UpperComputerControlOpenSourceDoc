// Copyright 2026 pnx
// Licensed under the MIT License.

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "rm_bool_trigger_service_caller/rm_bool_trigger_service_caller_parameters.hpp"

namespace rm_bool_trigger_service_caller
{

class RmBoolTriggerServiceCaller : public rclcpp::Node
{
public:
    explicit RmBoolTriggerServiceCaller(
        const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    using Trigger = std_srvs::srv::Trigger;

    void validateParameters() const;
    void handleBoolMessage(const std_msgs::msg::Bool::SharedPtr msg);
    void startServiceRequest();
    void handleServiceResponse(rclcpp::Client<Trigger>::SharedFuture future);
    void handleServiceResponseTimeout();
    void finishServiceRequest(bool success, const std::string & message);
    bool waitForServiceIfNeeded();
    bool completeRequest(std::optional<int64_t> * pending_request_id = nullptr);

    std::shared_ptr<ParamListener> param_listener_;
    Params params_;

    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscription_;
    rclcpp::Client<Trigger>::SharedPtr client_;
    rclcpp::TimerBase::SharedPtr response_timeout_timer_;

    bool previous_bool_value_{false};

    std::atomic<bool> request_in_flight_{false};
    std::mutex request_state_mutex_;
    std::optional<int64_t> pending_request_id_;
};

}  // namespace rm_bool_trigger_service_caller
