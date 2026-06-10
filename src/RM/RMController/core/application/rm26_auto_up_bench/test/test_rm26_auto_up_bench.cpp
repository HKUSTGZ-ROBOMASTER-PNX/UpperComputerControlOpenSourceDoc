// Copyright 2026 pnx
// Licensed under the MIT License.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/client.hpp>
#include <rclcpp_action/client_goal_handle.hpp>
#include <rclcpp_action/create_client.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "rm26_auto_up_bench/rm26_auto_up_bench.hpp"
#include "rm_controller_interface/action/auto_up_bench.hpp"
#include "rm_message/srv/get_chassis_control_source_list.hpp"
#include "rm_message/srv/get_current_chassis_control_source.hpp"
#include "rm_message/srv/set_current_chassis_control_source.hpp"

namespace rm26_auto_up_bench
{
namespace
{

using namespace std::chrono_literals;

class Rm26AutoUpBenchFlowTest : public ::testing::Test
{
protected:
    using Trigger = std_srvs::srv::Trigger;
    using AutoUpBench = rm_controller_interface::action::AutoUpBench;
    using GoalHandleAutoUpBench = rclcpp_action::ClientGoalHandle<AutoUpBench>;
    using GetChassisControlSourceList = rm_message::srv::GetChassisControlSourceList;
    using GetCurrentChassisControlSource = rm_message::srv::GetCurrentChassisControlSource;
    using SetCurrentChassisControlSource = rm_message::srv::SetCurrentChassisControlSource;

    struct SourceBehavior
    {
        bool success{true};
        std::string message;
    };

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
    {
        StartSystem({});
    }

    void TearDown() override
    {
        StopSystem();
    }

    void RestartSystem(const std::vector<rclcpp::Parameter> & extra_parameters)
    {
        StopSystem();
        StartSystem(extra_parameters);
    }

    void StartSystem(const std::vector<rclcpp::Parameter> & extra_parameters)
    {
        ResetState();

        helper_node_ = std::make_shared<rclcpp::Node>("rm26_auto_up_bench_test_helper");
        CreateFakeServices();
        CreateClients();

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides(BuildParameters(extra_parameters));
        dut_node_ = std::make_shared<Rm26AutoUpBench>(options);

        executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
        executor_->add_node(helper_node_);
        executor_->add_node(dut_node_);
        executor_thread_ = std::thread([this]() {executor_->spin();});

        ASSERT_TRUE(trigger_client_->wait_for_service(2s));
        ASSERT_TRUE(action_client_->wait_for_action_server(2s));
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

        action_client_.reset();
        trigger_client_.reset();

        set_current_service_.reset();
        get_current_service_.reset();
        get_list_service_.reset();
        arm_support_service_.reset();

        helper_node_.reset();
        dut_node_.reset();
        executor_.reset();
    }

    void ResetState()
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_source_ = original_source_;
        available_sources_ = {original_source_, "/test/keyboard", target_source_};
        arm_support_success_ = true;
        arm_support_message_.clear();
        arm_support_call_count_ = 0;
        set_source_behaviors_.clear();
        set_source_delays_.clear();
        set_source_requests_.clear();
        last_feedback_step_name_.clear();
    }

    std::vector<rclcpp::Parameter> BuildParameters(
        const std::vector<rclcpp::Parameter> & extra_parameters) const
    {
        std::vector<rclcpp::Parameter> parameters = {
            rclcpp::Parameter("trigger_service_name", trigger_service_name_),
            rclcpp::Parameter("action_name", action_name_),
            rclcpp::Parameter("arm_support_service_name", arm_support_service_name_),
            rclcpp::Parameter("arm_support_wait_for_service_timeout_sec", 1.0),
            rclcpp::Parameter("arm_support_response_timeout_sec", 1.0),
            rclcpp::Parameter(
                "get_chassis_control_source_list_service_name",
                get_list_service_name_),
            rclcpp::Parameter(
                "get_current_chassis_control_source_service_name",
                get_current_service_name_),
            rclcpp::Parameter(
                "set_current_chassis_control_source_service_name",
                set_current_service_name_),
            rclcpp::Parameter("chassis_control_source_wait_for_service_timeout_sec", 1.0),
            rclcpp::Parameter("chassis_control_source_response_timeout_sec", 1.0),
            rclcpp::Parameter("wait_after_arm_support_sec", 0.0),
            rclcpp::Parameter("wait_after_arm_raise_sec", 0.0),
            rclcpp::Parameter("wait_after_rear_support_enable_sec", 0.0),
            rclcpp::Parameter("chassis_twist_topic", target_source_),
            rclcpp::Parameter("chassis_twist_frame_id", "base_link"),
            rclcpp::Parameter("twist_publish_rate_hz", 20.0),
            rclcpp::Parameter("first_motion_twist", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}),
            rclcpp::Parameter("first_motion_duration_sec", 0.0),
            rclcpp::Parameter("arm_raise_topic", "/test/arm_raise"),
            rclcpp::Parameter("rear_support_enable_topics", std::vector<std::string>{"/test/rear_support_enable"}),
            rclcpp::Parameter("second_motion_twist", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}),
            rclcpp::Parameter("second_motion_duration_sec", 0.0),
            rclcpp::Parameter("rear_support_retract_topics", std::vector<std::string>{"/test/rear_support_retract"}),
            rclcpp::Parameter("arm_home_topic", "/test/arm_home"),
        };

        parameters.insert(parameters.end(), extra_parameters.begin(), extra_parameters.end());
        return parameters;
    }

    void CreateFakeServices()
    {
        arm_support_service_ = helper_node_->create_service<Trigger>(
            arm_support_service_name_,
            [this](
                const std::shared_ptr<Trigger::Request> request,
                std::shared_ptr<Trigger::Response> response)
            {
                (void)request;
                std::lock_guard<std::mutex> lock(state_mutex_);
                ++arm_support_call_count_;
                response->success = arm_support_success_;
                response->message = arm_support_message_;
            });

        get_list_service_ = helper_node_->create_service<GetChassisControlSourceList>(
            get_list_service_name_,
            [this](
                const std::shared_ptr<GetChassisControlSourceList::Request> request,
                std::shared_ptr<GetChassisControlSourceList::Response> response)
            {
                (void)request;
                std::lock_guard<std::mutex> lock(state_mutex_);
                response->sources = available_sources_;
            });

        get_current_service_ = helper_node_->create_service<GetCurrentChassisControlSource>(
            get_current_service_name_,
            [this](
                const std::shared_ptr<GetCurrentChassisControlSource::Request> request,
                std::shared_ptr<GetCurrentChassisControlSource::Response> response)
            {
                (void)request;
                std::lock_guard<std::mutex> lock(state_mutex_);
                response->source = current_source_;
            });

        set_current_service_ = helper_node_->create_service<SetCurrentChassisControlSource>(
            set_current_service_name_,
            [this](
                const std::shared_ptr<SetCurrentChassisControlSource::Request> request,
                std::shared_ptr<SetCurrentChassisControlSource::Response> response)
            {
                SourceBehavior behavior;
                std::chrono::milliseconds delay{0};
                bool success = false;

                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    set_source_requests_.push_back(request->source);

                    auto behavior_it = set_source_behaviors_.find(request->source);
                    auto delay_it = set_source_delays_.find(request->source);
                    const bool known_source =
                        std::find(
                        available_sources_.begin(),
                        available_sources_.end(),
                        request->source) != available_sources_.end();

                    if (behavior_it != set_source_behaviors_.end()) {
                        behavior = behavior_it->second;
                        success = behavior.success;
                    } else {
                        success = known_source;
                    }

                    if (delay_it != set_source_delays_.end()) {
                        delay = delay_it->second;
                    }
                }

                if (delay.count() > 0) {
                    std::this_thread::sleep_for(delay);
                }

                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    response->success = success;
                    if (success) {
                        current_source_ = request->source;
                    }

                    response->current_source = current_source_;
                    if (!behavior.message.empty()) {
                        response->message = behavior.message;
                    } else if (success) {
                        response->message = "Current control source: " + current_source_;
                    } else {
                        response->message = "Rejected control source: " + request->source;
                    }
                }
            });
    }

    void CreateClients()
    {
        trigger_client_ = helper_node_->create_client<Trigger>(trigger_service_name_);
        action_client_ = rclcpp_action::create_client<AutoUpBench>(helper_node_, action_name_);
    }

    bool WaitUntil(const std::function<bool()> & predicate, std::chrono::milliseconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(10ms);
        }

        return predicate();
    }

    std::shared_ptr<Trigger::Response> CallTrigger()
    {
        auto request = std::make_shared<Trigger::Request>();
        auto future = trigger_client_->async_send_request(request);
        EXPECT_EQ(future.wait_for(2s), std::future_status::ready);
        return future.get();
    }

    GoalHandleAutoUpBench::SharedPtr SendActionGoal()
    {
        AutoUpBench::Goal goal;
        auto goal_options = typename rclcpp_action::Client<AutoUpBench>::SendGoalOptions();
        goal_options.feedback_callback =
            [this](
                GoalHandleAutoUpBench::SharedPtr,
                const std::shared_ptr<const AutoUpBench::Feedback> feedback)
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                last_feedback_step_name_ = feedback->current_step_name;
            };

        auto future = action_client_->async_send_goal(goal, goal_options);
        EXPECT_EQ(future.wait_for(2s), std::future_status::ready);
        return future.get();
    }

    GoalHandleAutoUpBench::WrappedResult WaitForActionResult(
        const GoalHandleAutoUpBench::SharedPtr & goal_handle)
    {
        auto future = action_client_->async_get_result(goal_handle);
        EXPECT_EQ(future.wait_for(3s), std::future_status::ready);
        return future.get();
    }

    void SetAvailableSources(const std::vector<std::string> & sources)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        available_sources_ = sources;
    }

    void SetCurrentSource(const std::string & source)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_source_ = source;
    }

    void SetSourceBehavior(
        const std::string & source,
        bool success,
        const std::string & message = "")
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        set_source_behaviors_[source] = SourceBehavior{success, message};
    }

    void SetSourceDelay(
        const std::string & source,
        std::chrono::milliseconds delay)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        set_source_delays_[source] = delay;
    }

    int ArmSupportCallCount() const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return arm_support_call_count_;
    }

    std::string CurrentSource() const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return current_source_;
    }

    std::vector<std::string> SetSourceRequests() const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return set_source_requests_;
    }

    std::string LastFeedbackStepName() const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return last_feedback_step_name_;
    }

    const std::string trigger_service_name_{"/test/rm26_auto_up_bench/trigger"};
    const std::string action_name_{"/test/rm26_auto_up_bench/execute"};
    const std::string arm_support_service_name_{"/test/rm26_auto_up_bench/arm_support"};
    const std::string get_list_service_name_{"/test/rm26_auto_up_bench/get_control_source_list"};
    const std::string get_current_service_name_{"/test/rm26_auto_up_bench/get_current_control_source"};
    const std::string set_current_service_name_{"/test/rm26_auto_up_bench/set_current_control_source"};
    const std::string original_source_{"/test/remote"};
    const std::string target_source_{"/test/chassis_cmd"};

    mutable std::mutex state_mutex_;
    std::string current_source_;
    std::vector<std::string> available_sources_;
    bool arm_support_success_{true};
    std::string arm_support_message_;
    int arm_support_call_count_{0};
    std::unordered_map<std::string, SourceBehavior> set_source_behaviors_;
    std::unordered_map<std::string, std::chrono::milliseconds> set_source_delays_;
    std::vector<std::string> set_source_requests_;
    std::string last_feedback_step_name_;

    rclcpp::Node::SharedPtr helper_node_;
    std::shared_ptr<Rm26AutoUpBench> dut_node_;
    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread executor_thread_;

    rclcpp::Client<Trigger>::SharedPtr trigger_client_;
    rclcpp_action::Client<AutoUpBench>::SharedPtr action_client_;

    rclcpp::Service<Trigger>::SharedPtr arm_support_service_;
    rclcpp::Service<GetChassisControlSourceList>::SharedPtr get_list_service_;
    rclcpp::Service<GetCurrentChassisControlSource>::SharedPtr get_current_service_;
    rclcpp::Service<SetCurrentChassisControlSource>::SharedPtr set_current_service_;
};

TEST_F(Rm26AutoUpBenchFlowTest, TriggerSuccessSwitchesAndRestoresControlSource)
{
    auto response = CallTrigger();

    ASSERT_NE(response, nullptr);
    EXPECT_TRUE(response->success);
    EXPECT_NE(
        response->message.find("auto up bench pipeline completed successfully"),
        std::string::npos);
    EXPECT_EQ(ArmSupportCallCount(), 1);
    EXPECT_EQ(CurrentSource(), original_source_);
    EXPECT_EQ(
        SetSourceRequests(),
        (std::vector<std::string>{target_source_, original_source_}));
}

TEST_F(Rm26AutoUpBenchFlowTest, TriggerFailsWhenTargetSourceIsMissingFromList)
{
    SetAvailableSources({original_source_, "/test/keyboard"});

    auto response = CallTrigger();

    ASSERT_NE(response, nullptr);
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("list check failed"), std::string::npos);
    EXPECT_EQ(ArmSupportCallCount(), 0);
    EXPECT_TRUE(SetSourceRequests().empty());
    EXPECT_EQ(CurrentSource(), original_source_);
}

TEST_F(Rm26AutoUpBenchFlowTest, TriggerFailsWhenSwitchToTargetFails)
{
    SetSourceBehavior(target_source_, false, "switch rejected");

    auto response = CallTrigger();

    ASSERT_NE(response, nullptr);
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("switch to target failed"), std::string::npos);
    EXPECT_EQ(ArmSupportCallCount(), 0);
    EXPECT_EQ(SetSourceRequests(), (std::vector<std::string>{target_source_}));
    EXPECT_EQ(CurrentSource(), original_source_);
}

TEST_F(Rm26AutoUpBenchFlowTest, TriggerFailsWhenRestoreOriginalFails)
{
    SetSourceBehavior(original_source_, false, "restore rejected");

    auto response = CallTrigger();

    ASSERT_NE(response, nullptr);
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("restore original failed"), std::string::npos);
    EXPECT_EQ(ArmSupportCallCount(), 1);
    EXPECT_EQ(
        SetSourceRequests(),
        (std::vector<std::string>{target_source_, original_source_}));
    EXPECT_EQ(CurrentSource(), target_source_);
}

TEST_F(Rm26AutoUpBenchFlowTest, ActionCancelRestoresOriginalControlSource)
{
    RestartSystem({rclcpp::Parameter("wait_after_arm_support_sec", 0.5)});

    auto goal_handle = SendActionGoal();
    ASSERT_NE(goal_handle, nullptr);

    ASSERT_TRUE(WaitUntil(
        [this]() {return LastFeedbackStepName() == "wait_after_arm_support";},
        2s));

    auto cancel_future = action_client_->async_cancel_goal(goal_handle);
    ASSERT_EQ(cancel_future.wait_for(2s), std::future_status::ready);
    ASSERT_NE(cancel_future.get(), nullptr);

    const auto result = WaitForActionResult(goal_handle);
    EXPECT_EQ(result.code, rclcpp_action::ResultCode::CANCELED);
    ASSERT_NE(result.result, nullptr);
    EXPECT_FALSE(result.result->success);
    EXPECT_NE(result.result->message.find("Action canceled"), std::string::npos);
    EXPECT_EQ(CurrentSource(), original_source_);
    EXPECT_EQ(
        SetSourceRequests(),
        (std::vector<std::string>{target_source_, original_source_}));
}

TEST_F(Rm26AutoUpBenchFlowTest, TriggerRestoresOriginalAfterLateSwitchCompletion)
{
    RestartSystem({rclcpp::Parameter("chassis_control_source_response_timeout_sec", 0.05)});
    SetSourceDelay(target_source_, 150ms);

    auto response = CallTrigger();

    ASSERT_NE(response, nullptr);
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("switch to target failed"), std::string::npos);
    EXPECT_EQ(CurrentSource(), original_source_);
    EXPECT_EQ(
        SetSourceRequests(),
        (std::vector<std::string>{target_source_, original_source_}));
}

TEST_F(Rm26AutoUpBenchFlowTest, TriggerSucceedsAfterLateRestoreCompletion)
{
    RestartSystem({rclcpp::Parameter("chassis_control_source_response_timeout_sec", 0.05)});
    SetSourceDelay(original_source_, 150ms);

    auto response = CallTrigger();

    ASSERT_NE(response, nullptr);
    EXPECT_TRUE(response->success);
    EXPECT_EQ(ArmSupportCallCount(), 1);
    EXPECT_EQ(CurrentSource(), original_source_);
    EXPECT_EQ(
        SetSourceRequests(),
        (std::vector<std::string>{target_source_, original_source_}));
}

TEST_F(Rm26AutoUpBenchFlowTest, ActionCancelDuringRestoreFailureReturnsCanceledResult)
{
    SetSourceBehavior(original_source_, false, "restore rejected");
    SetSourceDelay(original_source_, 200ms);

    auto goal_handle = SendActionGoal();
    ASSERT_NE(goal_handle, nullptr);

    ASSERT_TRUE(WaitUntil(
        [this]() {return LastFeedbackStepName() == "arm_home";},
        2s));

    auto cancel_future = action_client_->async_cancel_goal(goal_handle);
    ASSERT_EQ(cancel_future.wait_for(2s), std::future_status::ready);
    ASSERT_NE(cancel_future.get(), nullptr);

    const auto result = WaitForActionResult(goal_handle);
    EXPECT_EQ(result.code, rclcpp_action::ResultCode::CANCELED);
    ASSERT_NE(result.result, nullptr);
    EXPECT_FALSE(result.result->success);
    EXPECT_NE(result.result->message.find("restore original failed"), std::string::npos);
    EXPECT_EQ(CurrentSource(), target_source_);
    EXPECT_EQ(
        SetSourceRequests(),
        (std::vector<std::string>{target_source_, original_source_}));
}

class Rm26AutoUpBenchParameterValidationTest : public ::testing::Test
{
protected:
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
};

TEST_F(Rm26AutoUpBenchParameterValidationTest, ThrowsOnEmptyControlSourceServiceName)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
        rclcpp::Parameter("get_current_chassis_control_source_service_name", ""),
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<Rm26AutoUpBench>(options);
            (void)node;
        },
        std::invalid_argument);
}

TEST_F(Rm26AutoUpBenchParameterValidationTest, ThrowsOnNegativeControlSourceTimeout)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
        rclcpp::Parameter("chassis_control_source_response_timeout_sec", -1.0),
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<Rm26AutoUpBench>(options);
            (void)node;
        },
        std::invalid_argument);
}

}  // namespace
}  // namespace rm26_auto_up_bench
