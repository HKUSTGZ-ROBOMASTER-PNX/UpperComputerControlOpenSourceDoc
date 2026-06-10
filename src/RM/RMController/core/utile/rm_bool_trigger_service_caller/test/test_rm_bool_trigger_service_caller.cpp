// Copyright 2026 pnx
// Licensed under the MIT License.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "rm_bool_trigger_service_caller/rm_bool_trigger_service_caller.hpp"

namespace rm_bool_trigger_service_caller
{
namespace
{

using namespace std::chrono_literals;

class RmBoolTriggerServiceCallerTest : public ::testing::Test
{
protected:
    using Trigger = std_srvs::srv::Trigger;

    static void SetUpTestSuite()
    {
        if (!rclcpp::ok()) {
            int argc = 0;
            char ** argv = nullptr;
            rclcpp::init(argc, argv);
        }
    }

    static void TearDownTestSuite()
    {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }

    void SetUp() override
    {}

    void TearDown() override
    {
        StopSystem();
    }

    void StartSystem(const std::vector<rclcpp::Parameter> & extra_parameters)
    {
        ResetState();

        helper_node_ = std::make_shared<rclcpp::Node>("rm_bool_trigger_service_caller_test_helper");
        trigger_service_ = helper_node_->create_service<Trigger>(
            service_name_,
            [this](
                const std::shared_ptr<Trigger::Request> request,
                std::shared_ptr<Trigger::Response> response)
            {
                (void)request;

                int delay_ms = 0;
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    ++service_call_count_;
                    if (!response_delays_ms_.empty()) {
                        delay_ms = response_delays_ms_.front();
                        response_delays_ms_.pop_front();
                    }
                }

                if (delay_ms > 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
                }

                response->success = true;
                response->message = "ok";
            });

        trigger_publisher_ = helper_node_->create_publisher<std_msgs::msg::Bool>(
            input_topic_,
            rclcpp::QoS(10));

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides(BuildParameters(extra_parameters));
        dut_node_ = std::make_shared<RmBoolTriggerServiceCaller>(options);

        executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
            rclcpp::ExecutorOptions(),
            2U);
        executor_->add_node(helper_node_);
        executor_->add_node(dut_node_);
        executor_thread_ = std::thread([this]() {executor_->spin();});

        ASSERT_TRUE(WaitFor(
            [this]() {
                return trigger_publisher_->get_subscription_count() > 0;
            },
            1s));
    }

    void StopSystem()
    {
        if (executor_) {
            executor_->cancel();
        }

        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }

        if (executor_) {
            if (helper_node_) {
                executor_->remove_node(helper_node_);
            }
            if (dut_node_) {
                executor_->remove_node(dut_node_);
            }
        }

        trigger_publisher_.reset();
        trigger_service_.reset();
        helper_node_.reset();
        dut_node_.reset();
        executor_.reset();
    }

    void ResetState()
    {
        service_call_count_.store(0);

        std::lock_guard<std::mutex> lock(state_mutex_);
        response_delays_ms_.clear();
    }

    std::vector<rclcpp::Parameter> BuildParameters(
        const std::vector<rclcpp::Parameter> & extra_parameters) const
    {
        std::vector<rclcpp::Parameter> parameters = {
            rclcpp::Parameter("input_topic", input_topic_),
            rclcpp::Parameter("service_name", service_name_),
            rclcpp::Parameter("subscription_queue_size", 10),
            rclcpp::Parameter("wait_for_service_timeout_sec", 0.2),
            rclcpp::Parameter("service_response_timeout_sec", 1.0),
        };

        parameters.insert(parameters.end(), extra_parameters.begin(), extra_parameters.end());
        return parameters;
    }

    void SetResponseDelays(const std::vector<int> & delays_ms)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        response_delays_ms_ = std::deque<int>(delays_ms.begin(), delays_ms.end());
    }

    void PublishBool(const bool value)
    {
        std_msgs::msg::Bool msg;
        msg.data = value;
        trigger_publisher_->publish(msg);
    }

    bool WaitFor(const std::function<bool()> & condition, const std::chrono::milliseconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;

        while (std::chrono::steady_clock::now() < deadline) {
            if (condition()) {
                return true;
            }
            std::this_thread::sleep_for(10ms);
        }

        return condition();
    }

    std::shared_ptr<rclcpp::Node> helper_node_;
    std::shared_ptr<RmBoolTriggerServiceCaller> dut_node_;

    rclcpp::Service<Trigger>::SharedPtr trigger_service_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr trigger_publisher_;

    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread executor_thread_;

    std::atomic<int> service_call_count_{0};
    std::mutex state_mutex_;
    std::deque<int> response_delays_ms_;

    const std::string input_topic_ = "/test/rm_bool_trigger_service_caller/input";
    const std::string service_name_ = "/test/rm_bool_trigger_service_caller/trigger";
};

TEST_F(RmBoolTriggerServiceCallerTest, FalseDoesNotTriggerAndTrueDoesTrigger)
{
    StartSystem({});

    PublishBool(false);
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(service_call_count_.load(), 0);

    PublishBool(true);
    EXPECT_TRUE(WaitFor(
        [this]() {
            return service_call_count_.load() == 1;
        },
        1s));

    PublishBool(true);
    EXPECT_TRUE(WaitFor(
        [this]() {
            return service_call_count_.load() == 2;
        },
        1s));
}

TEST_F(RmBoolTriggerServiceCallerTest, ResponseTimeoutReleasesInFlightState)
{
    StartSystem({rclcpp::Parameter("service_response_timeout_sec", 0.05)});
    SetResponseDelays({200, 0});

    PublishBool(true);
    EXPECT_TRUE(WaitFor(
        [this]() {
            return service_call_count_.load() == 1;
        },
        1s));

    PublishBool(true);
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(service_call_count_.load(), 1);

    PublishBool(true);
    EXPECT_TRUE(WaitFor(
        [this]() {
            return service_call_count_.load() == 2;
        },
        1s));
}

}  // namespace
}  // namespace rm_bool_trigger_service_caller
