// Copyright 2026 pnx
// Licensed under the MIT License.

#include "rm_bool_trigger_service_caller/rm_bool_trigger_service_caller.hpp"

#include <chrono>
#include <functional>
#include <stdexcept>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace rm_bool_trigger_service_caller
{

RmBoolTriggerServiceCaller::RmBoolTriggerServiceCaller(const rclcpp::NodeOptions & options)
: rclcpp::Node("rm_bool_trigger_service_caller", options)
{
    param_listener_ = std::make_shared<ParamListener>(this->get_node_parameters_interface());
    params_ = param_listener_->get_params();

    validateParameters();

    client_ = this->create_client<Trigger>(params_.service_name);

    subscription_ = this->create_subscription<std_msgs::msg::Bool>(
        params_.input_topic,
        rclcpp::QoS(static_cast<std::size_t>(params_.subscription_queue_size)),
        std::bind(&RmBoolTriggerServiceCaller::handleBoolMessage, this, std::placeholders::_1));

    RCLCPP_INFO(
        this->get_logger(),
        "rm_bool_trigger_service_caller ready: input_topic=%s, service_name=%s, "
        "subscription_queue_size=%ld, wait_for_service_timeout_sec=%.3f, "
        "service_response_timeout_sec=%.3f",
        params_.input_topic.c_str(),
        params_.service_name.c_str(),
        params_.subscription_queue_size,
        params_.wait_for_service_timeout_sec,
        params_.service_response_timeout_sec);
}

void RmBoolTriggerServiceCaller::validateParameters() const
{
    if (params_.input_topic.empty()) {
        throw std::invalid_argument("Parameter 'input_topic' must not be empty");
    }

    if (params_.service_name.empty()) {
        throw std::invalid_argument("Parameter 'service_name' must not be empty");
    }

    if (params_.subscription_queue_size <= 0) {
        throw std::invalid_argument("Parameter 'subscription_queue_size' must be > 0");
    }

    if (params_.wait_for_service_timeout_sec < 0.0) {
        throw std::invalid_argument("Parameter 'wait_for_service_timeout_sec' must be >= 0");
    }

    if (params_.service_response_timeout_sec < 0.0) {
        throw std::invalid_argument("Parameter 'service_response_timeout_sec' must be >= 0");
    }
}

void RmBoolTriggerServiceCaller::handleBoolMessage(const std_msgs::msg::Bool::SharedPtr msg)
{

    if (!msg->data) {
        previous_bool_value_ = false;
        return;
    }

    if(previous_bool_value_ && msg->data) {
        RCLCPP_DEBUG(
            this->get_logger(),
            "Received true on '%s' but previous value was also true, ignoring to avoid duplicate service call",
            params_.input_topic.c_str());
        return;
    }

    bool expected = false;
    if (!request_in_flight_.compare_exchange_strong(expected, true)) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Ignoring true message on '%s' because service '%s' is still in flight",
            params_.input_topic.c_str(),
            params_.service_name.c_str());
        return;
    }

    startServiceRequest();

    previous_bool_value_ = msg->data;
}

void RmBoolTriggerServiceCaller::startServiceRequest()
{
    if (!waitForServiceIfNeeded()) {
        finishServiceRequest(false, "Target service is not available");
        return;
    }

    auto request = std::make_shared<Trigger::Request>();

    try {
        const auto future_and_request_id = client_->async_send_request(
            request,
            [this](rclcpp::Client<Trigger>::SharedFuture future) {
                handleServiceResponse(future);
            });

        std::lock_guard<std::mutex> lock(request_state_mutex_);
        pending_request_id_ = future_and_request_id.request_id;

        if (response_timeout_timer_) {
            response_timeout_timer_->cancel();
            response_timeout_timer_.reset();
        }

        if (params_.service_response_timeout_sec > 0.0) {
            const auto timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(params_.service_response_timeout_sec));

            response_timeout_timer_ = this->create_wall_timer(
                timeout,
                std::bind(&RmBoolTriggerServiceCaller::handleServiceResponseTimeout, this));
        }
    } catch (const std::exception & e) {
        finishServiceRequest(
            false,
            std::string("Exception while sending service request: ") + e.what());
        return;
    }

    RCLCPP_INFO(
        this->get_logger(),
        "Received true on '%s', calling service '%s'",
        params_.input_topic.c_str(),
        params_.service_name.c_str());
}

void RmBoolTriggerServiceCaller::handleServiceResponse(
    rclcpp::Client<Trigger>::SharedFuture future)
{
    try {
        const auto response = future.get();
        if (!response) {
            finishServiceRequest(false, "Service returned a null response");
            return;
        }

        finishServiceRequest(response->success, response->message);
    } catch (const std::exception & e) {
        finishServiceRequest(
            false,
            std::string("Exception while receiving service response: ") + e.what());
    }
}

void RmBoolTriggerServiceCaller::handleServiceResponseTimeout()
{
    std::optional<int64_t> pending_request_id;
    if (!completeRequest(&pending_request_id)) {
        return;
    }

    if (pending_request_id.has_value()) {
        client_->remove_pending_request(*pending_request_id);
    }

    RCLCPP_ERROR(
        this->get_logger(),
        "Timed out waiting %.3f s for response from service '%s'",
        params_.service_response_timeout_sec,
        params_.service_name.c_str());
}

void RmBoolTriggerServiceCaller::finishServiceRequest(
    const bool success,
    const std::string & message)
{
    if (!completeRequest()) {
        return;
    }

    const std::string final_message = message.empty() ? std::string("(empty response message)") : message;

    if (success) {
        RCLCPP_INFO(
            this->get_logger(),
            "Service '%s' succeeded: %s",
            params_.service_name.c_str(),
            final_message.c_str());
        return;
    }

    RCLCPP_ERROR(
        this->get_logger(),
        "Service '%s' failed: %s",
        params_.service_name.c_str(),
        final_message.c_str());
}

bool RmBoolTriggerServiceCaller::waitForServiceIfNeeded()
{
    if (client_->service_is_ready()) {
        return true;
    }

    if (params_.wait_for_service_timeout_sec == 0.0) {
        RCLCPP_ERROR(
            this->get_logger(),
            "Service '%s' is not ready and wait_for_service_timeout_sec is 0.0",
            params_.service_name.c_str());
        return false;
    }

    RCLCPP_WARN(
        this->get_logger(),
        "Waiting up to %.3f s for service '%s'",
        params_.wait_for_service_timeout_sec,
        params_.service_name.c_str());

    const bool ready = client_->wait_for_service(
        std::chrono::duration<double>(params_.wait_for_service_timeout_sec));

    if (!ready) {
        RCLCPP_ERROR(
            this->get_logger(),
            "Timed out waiting for service '%s'",
            params_.service_name.c_str());
        return false;
    }

    return true;
}

bool RmBoolTriggerServiceCaller::completeRequest(std::optional<int64_t> * pending_request_id)
{
    if (!request_in_flight_.exchange(false)) {
        return false;
    }

    std::lock_guard<std::mutex> lock(request_state_mutex_);

    if (pending_request_id != nullptr) {
        *pending_request_id = pending_request_id_;
    }

    pending_request_id_.reset();

    if (response_timeout_timer_) {
        response_timeout_timer_->cancel();
        response_timeout_timer_.reset();
    }

    return true;
}

}  // namespace rm_bool_trigger_service_caller

RCLCPP_COMPONENTS_REGISTER_NODE(rm_bool_trigger_service_caller::RmBoolTriggerServiceCaller)
