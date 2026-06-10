// Copyright 2026 pnx
// Licensed under the MIT License.

#include "rm26_auto_up_bench/rm26_auto_up_bench.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <future>
#include <stdexcept>
#include <thread>
#include <utility>

#include <rclcpp/create_client.hpp>
#include <rclcpp/create_service.hpp>
#include <rclcpp_action/create_server.hpp>

namespace rm26_auto_up_bench
{
namespace
{

using SteadyClock = std::chrono::steady_clock;
constexpr std::uint8_t kTotalSteps = 10;
constexpr auto kControlSourceVerificationPollPeriod = std::chrono::milliseconds(50);
constexpr double kControlSourceVerificationGraceSec = 0.5;

class ScopedExit
{
public:
    explicit ScopedExit(std::function<void()> fn)
    : fn_(std::move(fn))
    {
    }

    ~ScopedExit()
    {
        if (fn_) {
            fn_();
        }
    }

private:
    std::function<void()> fn_;
};

double elapsedMs(const SteadyClock::time_point start_time)
{
    return std::chrono::duration<double, std::milli>(
                              SteadyClock::now() - start_time)
                  .count();
}

std::string ensureMessage(const std::string & fallback, std::string message)
{
    if (message.empty()) {
        return fallback;
    }
    return message;
}

std::string appendMessage(std::string base, const std::string & extra)
{
    if (base.empty()) {
        return extra;
    }
    if (extra.empty()) {
        return base;
    }
    return base + "; " + extra;
}

std::string joinStrings(const std::vector<std::string> & values)
{
    std::string result;
    for (size_t index = 0; index < values.size(); ++index) {
        if (index > 0) {
            result += ", ";
        }
        result += values[index];
    }
    return result;
}

}  // namespace

Rm26AutoUpBench::Rm26AutoUpBench(const rclcpp::NodeOptions & options)
: rclcpp::Node("rm26_auto_up_bench", options)
{
    param_listener_ = std::make_shared<rm26_auto_up_bench::ParamListener>(
                this->get_node_parameters_interface());
    params_ = param_listener_->get_params();

    validateParameters();

    first_motion_twist_ = makeTwistMessage(params_.first_motion_twist);
    second_motion_twist_ = makeTwistMessage(params_.second_motion_twist);

    callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    arm_support_client_ = rclcpp::create_client<Trigger>(
                this->get_node_base_interface(),
                this->get_node_graph_interface(),
                this->get_node_services_interface(),
                params_.arm_support_service_name,
                rclcpp::ServicesQoS(),
                callback_group_);

    get_chassis_control_source_list_client_ = rclcpp::create_client<GetChassisControlSourceList>(
                this->get_node_base_interface(),
                this->get_node_graph_interface(),
                this->get_node_services_interface(),
                params_.get_chassis_control_source_list_service_name,
                rclcpp::ServicesQoS(),
                callback_group_);

    get_current_chassis_control_source_client_ =
        rclcpp::create_client<GetCurrentChassisControlSource>(
            this->get_node_base_interface(),
            this->get_node_graph_interface(),
            this->get_node_services_interface(),
            params_.get_current_chassis_control_source_service_name,
            rclcpp::ServicesQoS(),
            callback_group_);

    set_current_chassis_control_source_client_ =
        rclcpp::create_client<SetCurrentChassisControlSource>(
            this->get_node_base_interface(),
            this->get_node_graph_interface(),
            this->get_node_services_interface(),
            params_.set_current_chassis_control_source_service_name,
            rclcpp::ServicesQoS(),
            callback_group_);

    chassis_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
                params_.chassis_twist_topic,
                rclcpp::QoS(10));

    for (const auto & topic : params_.rear_support_enable_topics) {
        (void)getOrCreateBoolPublisher(topic);
    }

    for (const auto & topic : params_.rear_support_retract_topics) {
        (void)getOrCreateBoolPublisher(topic);
    }

    (void)getOrCreateBoolPublisher(params_.arm_raise_topic);
    (void)getOrCreateBoolPublisher(params_.arm_home_topic);

    using std::placeholders::_1;
    using std::placeholders::_2;

    trigger_service_ = rclcpp::create_service<Trigger>(
                this->get_node_base_interface(),
                this->get_node_services_interface(),
                params_.trigger_service_name,
                std::bind(&Rm26AutoUpBench::handleTrigger, this, _1, _2),
                rclcpp::ServicesQoS(),
                callback_group_);

    action_server_ = rclcpp_action::create_server<AutoUpBench>(
                this,
                params_.action_name,
                std::bind(&Rm26AutoUpBench::handleGoal, this, _1, _2),
                std::bind(&Rm26AutoUpBench::handleCancel, this, _1),
                std::bind(&Rm26AutoUpBench::handleAccepted, this, _1),
                rcl_action_server_get_default_options(),
                callback_group_);

    RCLCPP_INFO(
                get_logger(),
                "rm26_auto_up_bench ready: trigger=%s, action=%s, arm_support_service=%s, "
                "twist_topic=%s, get_list_service=%s, get_current_service=%s, set_current_service=%s",
                params_.trigger_service_name.c_str(),
                params_.action_name.c_str(),
                params_.arm_support_service_name.c_str(),
                params_.chassis_twist_topic.c_str(),
                params_.get_chassis_control_source_list_service_name.c_str(),
                params_.get_current_chassis_control_source_service_name.c_str(),
                params_.set_current_chassis_control_source_service_name.c_str());
}

Rm26AutoUpBench::~Rm26AutoUpBench()
{
    joinActionExecutionThread();
}

void Rm26AutoUpBench::validateParameters() const
{
    auto requireNonEmpty = [](const std::string & value, const char * name) {
            if (value.empty()) {
                throw std::invalid_argument(std::string("Parameter '") + name + "' must not be empty");
            }
        };

    auto requireTopicList = [](const std::vector<std::string> & topics, const char * name) {
            if (topics.empty()) {
                throw std::invalid_argument(std::string("Parameter '") + name + "' must not be empty");
            }
            for (const auto & topic : topics) {
                if (topic.empty()) {
                    throw std::invalid_argument(
                                        std::string("Parameter '") + name + "' must not contain empty topic names");
                }
            }
        };

    requireNonEmpty(params_.trigger_service_name, "trigger_service_name");
    requireNonEmpty(params_.action_name, "action_name");
    requireNonEmpty(params_.arm_support_service_name, "arm_support_service_name");
    requireNonEmpty(
        params_.get_chassis_control_source_list_service_name,
        "get_chassis_control_source_list_service_name");
    requireNonEmpty(
        params_.get_current_chassis_control_source_service_name,
        "get_current_chassis_control_source_service_name");
    requireNonEmpty(
        params_.set_current_chassis_control_source_service_name,
        "set_current_chassis_control_source_service_name");
    requireNonEmpty(params_.chassis_twist_topic, "chassis_twist_topic");
    requireNonEmpty(params_.chassis_twist_frame_id, "chassis_twist_frame_id");
    requireNonEmpty(params_.arm_raise_topic, "arm_raise_topic");
    requireNonEmpty(params_.arm_home_topic, "arm_home_topic");
    requireTopicList(params_.rear_support_enable_topics, "rear_support_enable_topics");
    requireTopicList(params_.rear_support_retract_topics, "rear_support_retract_topics");

    if (params_.first_motion_twist.size() != 6) {
        throw std::invalid_argument("Parameter 'first_motion_twist' must contain exactly 6 values");
    }
    if (params_.second_motion_twist.size() != 6) {
        throw std::invalid_argument("Parameter 'second_motion_twist' must contain exactly 6 values");
    }
    if (params_.wait_after_arm_support_sec < 0.0) {
        throw std::invalid_argument("Parameter 'wait_after_arm_support_sec' must be >= 0");
    }
    if (params_.wait_after_arm_raise_sec < 0.0) {
        throw std::invalid_argument("Parameter 'wait_after_arm_raise_sec' must be >= 0");
    }
    if (params_.wait_after_rear_support_enable_sec < 0.0) {
        throw std::invalid_argument(
                        "Parameter 'wait_after_rear_support_enable_sec' must be >= 0");
    }
    if (params_.first_motion_duration_sec < 0.0) {
        throw std::invalid_argument("Parameter 'first_motion_duration_sec' must be >= 0");
    }
    if (params_.second_motion_duration_sec < 0.0) {
        throw std::invalid_argument("Parameter 'second_motion_duration_sec' must be >= 0");
    }
    if (params_.twist_publish_rate_hz <= 0.0) {
        throw std::invalid_argument("Parameter 'twist_publish_rate_hz' must be > 0");
    }
    if (params_.arm_support_wait_for_service_timeout_sec < 0.0) {
        throw std::invalid_argument(
                        "Parameter 'arm_support_wait_for_service_timeout_sec' must be >= 0");
    }
    if (params_.arm_support_response_timeout_sec < 0.0) {
        throw std::invalid_argument(
                        "Parameter 'arm_support_response_timeout_sec' must be >= 0");
    }
    if (params_.chassis_control_source_wait_for_service_timeout_sec < 0.0) {
        throw std::invalid_argument(
                        "Parameter 'chassis_control_source_wait_for_service_timeout_sec' must be >= 0");
    }
    if (params_.chassis_control_source_response_timeout_sec < 0.0) {
        throw std::invalid_argument(
                        "Parameter 'chassis_control_source_response_timeout_sec' must be >= 0");
    }
}

geometry_msgs::msg::Twist Rm26AutoUpBench::makeTwistMessage(
    const std::vector<double> & values) const
{
    geometry_msgs::msg::Twist twist;
    twist.linear.x = values[0];
    twist.linear.y = values[1];
    twist.linear.z = values[2];
    twist.angular.x = values[3];
    twist.angular.y = values[4];
    twist.angular.z = values[5];
    return twist;
}

geometry_msgs::msg::TwistStamped Rm26AutoUpBench::makeTwistStampedMessage(
    const geometry_msgs::msg::Twist & twist) const
{
    geometry_msgs::msg::TwistStamped stamped;
    stamped.header.stamp = this->now();
    stamped.header.frame_id = params_.chassis_twist_frame_id;
    stamped.twist = twist;
    return stamped;
}

void Rm26AutoUpBench::publishZeroTwist()
{
    chassis_twist_pub_->publish(makeTwistStampedMessage(geometry_msgs::msg::Twist()));
}

bool Rm26AutoUpBench::tryAcquireExecutionSlot()
{
    bool expected = false;
    return execution_slot_taken_.compare_exchange_strong(expected, true);
}

void Rm26AutoUpBench::releaseExecutionSlot()
{
    updateCurrentActionStep(0, "");
    execution_slot_taken_.store(false);
}

void Rm26AutoUpBench::joinActionExecutionThread()
{
    std::thread thread_to_join;
    {
        std::lock_guard<std::mutex> lock(action_thread_mutex_);
        if (action_execution_thread_.joinable()) {
            thread_to_join = std::move(action_execution_thread_);
        }
    }

    if (thread_to_join.joinable()) {
        thread_to_join.join();
    }
}

bool Rm26AutoUpBench::isCancelRequested(const ExecutionContext & context) const
{
    return context.goal_handle && context.goal_handle->is_canceling();
}

void Rm26AutoUpBench::updateCurrentActionStep(
    std::uint8_t step_index,
    const std::string & step_name)
{
    std::lock_guard<std::mutex> lock(action_step_mutex_);
    current_action_step_index_ = step_index;
    current_action_step_name_ = step_name;
}

std::pair<std::uint8_t, std::string> Rm26AutoUpBench::currentActionStep() const
{
    std::lock_guard<std::mutex> lock(action_step_mutex_);
    return {current_action_step_index_, current_action_step_name_};
}

void Rm26AutoUpBench::publishActionFeedback(
    const ExecutionContext & context,
    std::uint8_t step_index,
    std::uint8_t total_steps,
    const std::string & step_name,
    const std::string & state)
{
    if (!context.goal_handle || !context.goal_handle->is_executing()) {
        return;
    }

    auto feedback = std::make_shared<AutoUpBench::Feedback>();
    feedback->current_step_index = step_index;
    feedback->total_steps = total_steps;
    feedback->current_step_name = step_name;
    feedback->state = state;

    try {
        context.goal_handle->publish_feedback(feedback);
    } catch (const std::exception & e) {
        RCLCPP_WARN(
                        get_logger(),
                        "Failed to publish action feedback for step '%s': %s",
                        step_name.c_str(),
                        e.what());
    }
}

rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr Rm26AutoUpBench::getOrCreateBoolPublisher(
    const std::string & topic)
{
    const auto it = bool_publishers_.find(topic);
    if (it != bool_publishers_.end()) {
        return it->second;
    }

    auto publisher = this->create_publisher<std_msgs::msg::Bool>(topic, rclcpp::QoS(10));
    bool_publishers_.emplace(topic, publisher);
    return publisher;
}

void Rm26AutoUpBench::handleTrigger(
    const std::shared_ptr<Trigger::Request> request,
    std::shared_ptr<Trigger::Response> response)
{
    (void)request;

    if (!tryAcquireExecutionSlot()) {
        response->success = false;
        response->message = "auto up bench pipeline is already running";
        return;
    }

    ScopedExit release_slot([this]() {releaseExecutionSlot();});

    try {
        const ExecutionContext context;
        const auto result = executePipeline(context);
        response->success = (result.status == PipelineStatus::kSuccess);
        response->message = result.message;
    } catch (const std::exception & e) {
        response->success = false;
        response->message = std::string("Unhandled exception: ") + e.what();
        RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    }
}

rclcpp_action::GoalResponse Rm26AutoUpBench::handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const AutoUpBench::Goal> goal)
{
    (void)uuid;
    (void)goal;

    if (!tryAcquireExecutionSlot()) {
        RCLCPP_WARN(get_logger(), "Rejecting action goal because pipeline is already running");
        return rclcpp_action::GoalResponse::REJECT;
    }

    RCLCPP_INFO(get_logger(), "Accepted auto up bench action goal");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse Rm26AutoUpBench::handleCancel(
    const std::shared_ptr<GoalHandleAutoUpBench> goal_handle)
{
    auto [step_index, step_name] = currentActionStep();
    if (step_name.empty()) {
        step_name = "pending";
    }

    if (goal_handle->is_executing()) {
        auto feedback = std::make_shared<AutoUpBench::Feedback>();
        feedback->current_step_index = step_index;
        feedback->total_steps = kTotalSteps;
        feedback->current_step_name = step_name;
        feedback->state = "canceled";

        try {
            goal_handle->publish_feedback(feedback);
        } catch (const std::exception & e) {
            RCLCPP_WARN(
                                get_logger(),
                                "Failed to publish cancel feedback for step '%s': %s",
                                step_name.c_str(),
                                e.what());
        }
    }

    RCLCPP_WARN(
                get_logger(),
                "Accepted cancel request for auto up bench action at step %u (%s)",
                static_cast<unsigned int>(step_index),
                step_name.c_str());
    return rclcpp_action::CancelResponse::ACCEPT;
}

void Rm26AutoUpBench::handleAccepted(const std::shared_ptr<GoalHandleAutoUpBench> goal_handle)
{
    try {
        joinActionExecutionThread();

        if (!goal_handle->is_executing()) {
            goal_handle->execute();
        }

        auto self = std::static_pointer_cast<Rm26AutoUpBench>(this->shared_from_this());
        std::lock_guard<std::mutex> lock(action_thread_mutex_);
        action_execution_thread_ = std::thread(
            [self, goal_handle]() {self->executeAcceptedGoal(goal_handle);});
    } catch (const std::exception & e) {
        auto result = std::make_shared<AutoUpBench::Result>();
        result->success = false;
        result->message = std::string("Failed to start action execution thread: ") + e.what();

        RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());

        try {
            if (!goal_handle->is_executing()) {
                goal_handle->execute();
            }
            goal_handle->abort(result);
        } catch (const std::exception & inner) {
            RCLCPP_ERROR(
                                get_logger(),
                                "Failed to abort action after thread startup error: %s",
                                inner.what());
        }

        releaseExecutionSlot();
    }
}

void Rm26AutoUpBench::executeAcceptedGoal(
    const std::shared_ptr<GoalHandleAutoUpBench> goal_handle)
{
    ScopedExit release_slot([this]() {releaseExecutionSlot();});

    auto result = std::make_shared<AutoUpBench::Result>();

    try {
        const ExecutionContext context{goal_handle};
        const auto pipeline_result = executePipeline(context);

        result->success = (pipeline_result.status == PipelineStatus::kSuccess);
        result->message = pipeline_result.message;

        if (pipeline_result.status == PipelineStatus::kSuccess) {
            if (goal_handle->is_canceling()) {
                result->success = false;
                result->message = "Action canceled before publishing success result";
                goal_handle->canceled(result);
                return;
            }
            goal_handle->succeed(result);
            return;
        }

        if (goal_handle->is_canceling()) {
            goal_handle->canceled(result);
        } else {
            goal_handle->abort(result);
        }
    } catch (const std::exception & e) {
        result->success = false;
        result->message = std::string("Unhandled exception: ") + e.what();
        RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());

        try {
            if (goal_handle->is_canceling()) {
                goal_handle->canceled(result);
            } else {
                goal_handle->abort(result);
            }
        } catch (const std::exception & inner) {
            RCLCPP_ERROR(
                                get_logger(),
                                "Failed to publish terminal action result after unhandled exception: %s",
                                inner.what());
        }
    }
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::executePipeline(const ExecutionContext & context)
{
    ChassisControlSourceContext control_source_context;
    control_source_context.target_source = params_.chassis_twist_topic;

    auto result = prepareChassisControlSource(context, control_source_context);
    if (result.status != PipelineStatus::kSuccess) {
        const auto restore_result = restoreChassisControlSource(context, control_source_context);
        if (restore_result.status != PipelineStatus::kSuccess) {
            result.message = appendMessage(result.message, restore_result.message);
        }
        return result;
    }

    result = executeMainPipeline(context);

    const auto restore_result = restoreChassisControlSource(context, control_source_context);
    if (restore_result.status == PipelineStatus::kSuccess) {
        return result;
    }

    if (result.status == PipelineStatus::kSuccess) {
        return {
            PipelineStatus::kFailure,
            appendMessage(result.message, restore_result.message)};
    }

    result.message = appendMessage(result.message, restore_result.message);
    return result;
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::executeMainPipeline(
    const ExecutionContext & context)
{
    RCLCPP_INFO(get_logger(), "===== AUTO UP BENCH PIPELINE START =====");
    updateCurrentActionStep(0, "pending");
    bool rear_support_enabled = false;

    auto finalizeAfterRearSupport = [this, &rear_support_enabled](PipelineResult result) {
            if (!rear_support_enabled || result.status == PipelineStatus::kSuccess) {
                return result;
            }

            const auto cleanup_result = publishBoolTopics(params_.rear_support_retract_topics);
            rear_support_enabled = false;

            if (cleanup_result.status == PipelineStatus::kSuccess) {
                RCLCPP_WARN(
                    get_logger(),
                    "Rear support retract command sent during pipeline cleanup");
            } else {
                result.message += "; cleanup retract failed: " + cleanup_result.message;
            }

            return result;
        };

    auto result = executeStep(
                context,
                1,
                kTotalSteps,
                "call_arm_support",
        [this, &context]() {return callArmSupportService(context);});
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }

    result = executeStep(
                context,
                2,
                kTotalSteps,
                "wait_after_arm_support",
        [this, &context]() {
            return waitWithCancel(
                                params_.wait_after_arm_support_sec,
                                context,
                                "Action canceled while waiting after arm support");
                });
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }

    result = executeStep(
                context,
                3,
                kTotalSteps,
                "first_motion",
        [this, &context]() {
            return publishTwistForDuration(
                                first_motion_twist_,
                                params_.first_motion_duration_sec,
                                context,
                                "Action canceled during first chassis motion");
                });
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }

    result = executeStep(
                context,
                4,
                kTotalSteps,
                "raise_arm",
        [this]() {return publishBoolTopics({params_.arm_raise_topic});});
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }

    result = executeStep(
                context,
                5,
                kTotalSteps,
                "wait_after_arm_raise",
        [this, &context]() {
            return waitWithCancel(
                                params_.wait_after_arm_raise_sec,
                                context,
                                "Action canceled while waiting after arm raise");
                });
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }

    result = executeStep(
                context,
                6,
                kTotalSteps,
                "enable_rear_support",
        [this]() {return publishBoolTopics(params_.rear_support_enable_topics);});
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }
    rear_support_enabled = true;

    result = executeStep(
                context,
                7,
                kTotalSteps,
                "wait_after_rear_support_enable",
        [this, &context]() {
            return waitWithCancel(
                                params_.wait_after_rear_support_enable_sec,
                                context,
                                "Action canceled while waiting after rear support enable");
                });
    if (result.status != PipelineStatus::kSuccess) {
        return finalizeAfterRearSupport(result);
    }

    result = executeStep(
                context,
                8,
                kTotalSteps,
                "second_motion",
        [this, &context]() {
            return publishTwistForDuration(
                                second_motion_twist_,
                                params_.second_motion_duration_sec,
                                context,
                                "Action canceled during second chassis motion");
                });
    if (result.status != PipelineStatus::kSuccess) {
        return finalizeAfterRearSupport(result);
    }

    result = executeStep(
                context,
                9,
                kTotalSteps,
                "retract_rear_support",
        [this]() {return publishBoolTopics(params_.rear_support_retract_topics);});
    if (result.status != PipelineStatus::kSuccess) {
        return finalizeAfterRearSupport(result);
    }
    rear_support_enabled = false;

    result = executeStep(
                context,
                10,
                kTotalSteps,
                "arm_home",
        [this]() {return publishBoolTopics({params_.arm_home_topic});});
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }

    RCLCPP_INFO(get_logger(), "===== AUTO UP BENCH PIPELINE END (SUCCESS) =====");
    return {PipelineStatus::kSuccess, "auto up bench pipeline completed successfully"};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::prepareChassisControlSource(
    const ExecutionContext & context,
    ChassisControlSourceContext & control_source_context)
{
    std::vector<std::string> available_sources;
    auto result = getChassisControlSourceList(context, available_sources);
    if (result.status != PipelineStatus::kSuccess) {
        return {
            result.status,
            "list check failed: " + result.message};
    }

    if (std::find(
            available_sources.begin(),
            available_sources.end(),
            control_source_context.target_source) == available_sources.end())
    {
        const auto available_sources_text =
            available_sources.empty() ? std::string("<empty>") : joinStrings(available_sources);
        return {
            PipelineStatus::kFailure,
            "list check failed: target chassis control source '" +
            control_source_context.target_source +
            "' is not in available sources [" + available_sources_text + "]"};
    }

    result = getCurrentChassisControlSource(context, control_source_context.original_source);
    if (result.status != PipelineStatus::kSuccess) {
        return {
            result.status,
            "get current failed: " + result.message};
    }

    RCLCPP_INFO(
                get_logger(),
                "Preparing chassis control source switch: current=%s, target=%s",
                control_source_context.original_source.c_str(),
                control_source_context.target_source.c_str());

    if (control_source_context.original_source == control_source_context.target_source) {
        RCLCPP_INFO(
                    get_logger(),
                    "Chassis control source already set to target '%s'; no switch required",
                    control_source_context.target_source.c_str());
        return {
            PipelineStatus::kSuccess,
            "chassis control source already set to target"};
    }

    std::string current_source;
    result = setCurrentChassisControlSource(
                control_source_context.target_source,
                context,
                "switch to target",
                current_source);
    if (result.status != PipelineStatus::kSuccess) {
        std::string verified_source;
        const auto verify_result = waitForExpectedChassisControlSource(
                    context,
                    control_source_context.target_source,
                    "switch to target",
                    verified_source);
        if (verify_result.status == PipelineStatus::kSuccess) {
            control_source_context.switched = true;
            RCLCPP_WARN(
                        get_logger(),
                        "Switch to target did not complete cleanly, but current source became '%s'; "
                        "the original source will be restored before exit",
                        verified_source.c_str());
            result.message = appendMessage(
                result.message,
                "post-switch verification recovered target source");
        } else {
            result.message = appendMessage(result.message, verify_result.message);
        }
        return result;
    }

    control_source_context.switched = true;
    RCLCPP_INFO(
                get_logger(),
                "Switched chassis control source from '%s' to '%s'",
                control_source_context.original_source.c_str(),
                current_source.c_str());
    return {
        PipelineStatus::kSuccess,
        "chassis control source switched to target"};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::restoreChassisControlSource(
    const ExecutionContext & context,
    const ChassisControlSourceContext & control_source_context)
{
    if (!control_source_context.switched) {
        return {
            PipelineStatus::kSuccess,
            "chassis control source restore skipped"};
    }

    RCLCPP_INFO(
                get_logger(),
                "Restoring chassis control source from '%s' to '%s'",
                control_source_context.target_source.c_str(),
                control_source_context.original_source.c_str());

    std::string current_source;
    auto result = setCurrentChassisControlSource(
                control_source_context.original_source,
                context,
                "restore original",
                current_source,
                false);
    if (result.status != PipelineStatus::kSuccess) {
        std::string verified_source;
        const auto verify_result = waitForExpectedChassisControlSource(
                    context,
                    control_source_context.original_source,
                    "restore original",
                    verified_source);
        if (verify_result.status == PipelineStatus::kSuccess) {
            RCLCPP_WARN(
                        get_logger(),
                        "Restore original did not complete cleanly, but current source became '%s'",
                        verified_source.c_str());
            return {
                PipelineStatus::kSuccess,
                "original chassis control source restored after delayed confirmation"};
        }

        result.message = appendMessage(result.message, verify_result.message);
        RCLCPP_ERROR(get_logger(), "%s", result.message.c_str());
        return result;
    }

    RCLCPP_INFO(
                get_logger(),
                "Restored chassis control source to '%s'",
                current_source.c_str());
    return {
        PipelineStatus::kSuccess,
        "original chassis control source restored"};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::getChassisControlSourceList(
    const ExecutionContext & context,
    std::vector<std::string> & sources)
{
    auto request = std::make_shared<GetChassisControlSourceList::Request>();
    std::shared_ptr<GetChassisControlSourceList::Response> response;
    auto result = callService<GetChassisControlSourceList>(
                get_chassis_control_source_list_client_,
                request,
                params_.chassis_control_source_wait_for_service_timeout_sec,
                params_.chassis_control_source_response_timeout_sec,
                context,
                params_.get_chassis_control_source_list_service_name,
                "chassis control source list service",
                response);
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }

    sources = response->sources;
    return {
        PipelineStatus::kSuccess,
        "retrieved " + std::to_string(sources.size()) + " chassis control source(s)"};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::getCurrentChassisControlSource(
    const ExecutionContext & context,
    std::string & source,
    bool allow_action_cancel)
{
    auto request = std::make_shared<GetCurrentChassisControlSource::Request>();
    std::shared_ptr<GetCurrentChassisControlSource::Response> response;
    auto result = callService<GetCurrentChassisControlSource>(
                get_current_chassis_control_source_client_,
                request,
                params_.chassis_control_source_wait_for_service_timeout_sec,
                params_.chassis_control_source_response_timeout_sec,
                context,
                params_.get_current_chassis_control_source_service_name,
                "current chassis control source service",
                response,
                allow_action_cancel);
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }

    source = response->source;
    return {
        PipelineStatus::kSuccess,
        "current chassis control source is '" + source + "'"};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::waitForExpectedChassisControlSource(
    const ExecutionContext & context,
    const std::string & expected_source,
    const std::string & stage_name,
    std::string & observed_source)
{
    PipelineResult last_result{
        PipelineStatus::kFailure,
        stage_name + " verification did not observe a control source"};
    const auto verification_timeout_sec =
        std::max(
        params_.chassis_control_source_response_timeout_sec,
        kControlSourceVerificationGraceSec);
    const auto deadline =
        SteadyClock::now() +
        std::chrono::duration_cast<SteadyClock::duration>(
            std::chrono::duration<double>(verification_timeout_sec));

    while (rclcpp::ok()) {
        auto result = getCurrentChassisControlSource(context, observed_source, false);
        if (result.status == PipelineStatus::kSuccess) {
            if (observed_source == expected_source) {
                return {
                    PipelineStatus::kSuccess,
                    stage_name + " verification observed expected source '" +
                    expected_source + "'"};
            }

            last_result = {
                PipelineStatus::kFailure,
                stage_name + " verification observed current source '" +
                observed_source + "' instead of '" + expected_source + "'"};
        } else {
            last_result = {
                result.status,
                stage_name + " verification failed: " + result.message};
        }

        if (SteadyClock::now() >= deadline) {
            break;
        }

        std::this_thread::sleep_for(kControlSourceVerificationPollPeriod);
    }

    if (!rclcpp::ok()) {
        return {
            PipelineStatus::kFailure,
            "ROS shutdown during " + stage_name + " verification"};
    }

    return last_result;
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::setCurrentChassisControlSource(
    const std::string & source,
    const ExecutionContext & context,
    const std::string & stage_name,
    std::string & current_source,
    bool allow_action_cancel)
{
    auto request = std::make_shared<SetCurrentChassisControlSource::Request>();
    request->source = source;

    std::shared_ptr<SetCurrentChassisControlSource::Response> response;
    auto result = callService<SetCurrentChassisControlSource>(
                set_current_chassis_control_source_client_,
                request,
                params_.chassis_control_source_wait_for_service_timeout_sec,
                params_.chassis_control_source_response_timeout_sec,
                context,
                params_.set_current_chassis_control_source_service_name,
                "set current chassis control source service",
                response,
                allow_action_cancel);
    if (result.status != PipelineStatus::kSuccess) {
        return {
            result.status,
            stage_name + " failed: " + result.message};
    }

    current_source = response->current_source;
    if (!response->success) {
        return {
            PipelineStatus::kFailure,
            stage_name + " failed: " +
            ensureMessage("Set current chassis control source service returned failure", response->message)};
    }

    if (response->current_source != source) {
        return {
            PipelineStatus::kFailure,
            stage_name + " failed: requested '" + source +
            "', but current source is '" + response->current_source + "'"};
    }

    return {
        PipelineStatus::kSuccess,
        ensureMessage(stage_name + " completed", response->message)};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::executeStep(
    const ExecutionContext & context,
    std::uint8_t step_index,
    std::uint8_t total_steps,
    const std::string & step_name,
    const std::function<PipelineResult()> & step_fn)
{
    if (isCancelRequested(context)) {
        const auto message = "Action canceled before step '" + step_name + "'";
        RCLCPP_WARN(get_logger(), "%s", message.c_str());
        RCLCPP_WARN(get_logger(), "===== AUTO UP BENCH PIPELINE END (CANCELED) =====");
        return {PipelineStatus::kCanceled, message};
    }

    updateCurrentActionStep(step_index, step_name);
    publishActionFeedback(context, step_index, total_steps, step_name, "started");

    const auto start_time = SteadyClock::now();
    RCLCPP_INFO(
                get_logger(),
                "[step %u/%u] %s - start",
                static_cast<unsigned int>(step_index),
                static_cast<unsigned int>(total_steps),
                step_name.c_str());

    PipelineResult result;
    try {
        result = step_fn();
    } catch (const std::exception & e) {
        result = {
            PipelineStatus::kFailure,
            "Unhandled exception in step '" + step_name + "': " + e.what()};
    }

    const double step_elapsed_ms = elapsedMs(start_time);

    if (result.status == PipelineStatus::kSuccess) {
        publishActionFeedback(context, step_index, total_steps, step_name, "completed");
        RCLCPP_INFO(
                        get_logger(),
                        "[step %u/%u] %s - done in %.1f ms",
                        static_cast<unsigned int>(step_index),
                        static_cast<unsigned int>(total_steps),
                        step_name.c_str(),
                        step_elapsed_ms);
        return {
            PipelineStatus::kSuccess,
            ensureMessage("Step '" + step_name + "' completed", result.message)};
    }

    if (result.status == PipelineStatus::kCanceled) {
        publishActionFeedback(context, step_index, total_steps, step_name, "canceled");
        RCLCPP_WARN(
                        get_logger(),
                        "[step %u/%u] %s - canceled after %.1f ms: %s",
                        static_cast<unsigned int>(step_index),
                        static_cast<unsigned int>(total_steps),
                        step_name.c_str(),
                        step_elapsed_ms,
                        result.message.c_str());
        RCLCPP_WARN(get_logger(), "===== AUTO UP BENCH PIPELINE END (CANCELED) =====");
        return {
            PipelineStatus::kCanceled,
            ensureMessage("Action canceled in step '" + step_name + "'", result.message)};
    }

    publishActionFeedback(context, step_index, total_steps, step_name, "failed");
    RCLCPP_ERROR(
                get_logger(),
                "[step %u/%u] %s - FAILED after %.1f ms: %s",
                static_cast<unsigned int>(step_index),
                static_cast<unsigned int>(total_steps),
                step_name.c_str(),
                step_elapsed_ms,
                result.message.c_str());
    RCLCPP_ERROR(get_logger(), "===== AUTO UP BENCH PIPELINE END (FAILED) =====");
    return {
        PipelineStatus::kFailure,
        ensureMessage("Step '" + step_name + "' failed", result.message)};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::callArmSupportService(
    const ExecutionContext & context)
{
    auto request = std::make_shared<Trigger::Request>();
    std::shared_ptr<Trigger::Response> response;
    auto result = callService<Trigger>(
                arm_support_client_,
                request,
                params_.arm_support_wait_for_service_timeout_sec,
                params_.arm_support_response_timeout_sec,
                context,
                params_.arm_support_service_name,
                "arm support service",
                response);
    if (result.status != PipelineStatus::kSuccess) {
        return result;
    }

    if (!response->success) {
        return {
            PipelineStatus::kFailure,
            ensureMessage(
                                "Arm support service returned failure",
                                response->message)};
    }

    return {
        PipelineStatus::kSuccess,
        ensureMessage("Arm support service succeeded", response->message)};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::waitWithCancel(
    double seconds,
    const ExecutionContext & context,
    const std::string & cancel_message)
{
    if (seconds <= 0.0) {
        return {PipelineStatus::kSuccess, "Skipped zero-duration wait"};
    }

    const auto deadline = SteadyClock::now() +
        std::chrono::duration_cast<SteadyClock::duration>(
                                                            std::chrono::duration<double>(seconds));

    while (rclcpp::ok() && SteadyClock::now() < deadline) {
        if (isCancelRequested(context)) {
            return {PipelineStatus::kCanceled, cancel_message};
        }

        const auto now = SteadyClock::now();
        const auto sleep_until = std::min(
                        deadline,
                        now + std::chrono::milliseconds(20));
        std::this_thread::sleep_until(sleep_until);
    }

    if (!rclcpp::ok()) {
        return {PipelineStatus::kFailure, "ROS shutdown during timed wait"};
    }

    return {PipelineStatus::kSuccess, "Timed wait completed"};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::publishTwistForDuration(
    const geometry_msgs::msg::Twist & twist,
    double duration_sec,
    const ExecutionContext & context,
    const std::string & cancel_message)
{
    if (duration_sec <= 0.0) {
        publishZeroTwist();
        return {PipelineStatus::kSuccess, "Skipped zero-duration chassis motion"};
    }

    const auto publish_period = std::chrono::duration_cast<SteadyClock::duration>(
                std::chrono::duration<double>(1.0 / params_.twist_publish_rate_hz));
    const auto end_time = SteadyClock::now() +
        std::chrono::duration_cast<SteadyClock::duration>(
                                                            std::chrono::duration<double>(duration_sec));

    auto next_publish_time = SteadyClock::now();

    while (rclcpp::ok() && SteadyClock::now() < end_time) {
        if (isCancelRequested(context)) {
            publishZeroTwist();
            return {PipelineStatus::kCanceled, cancel_message};
        }

        chassis_twist_pub_->publish(makeTwistStampedMessage(twist));
        next_publish_time += publish_period;
        std::this_thread::sleep_until(std::min(next_publish_time, end_time));
    }

    publishZeroTwist();

    if (!rclcpp::ok()) {
        return {PipelineStatus::kFailure, "ROS shutdown during chassis motion"};
    }

    return {PipelineStatus::kSuccess, "Chassis motion completed"};
}

Rm26AutoUpBench::PipelineResult Rm26AutoUpBench::publishBoolTopics(
    const std::vector<std::string> & topics)
{
    auto msg = std_msgs::msg::Bool();
    msg.data = true;

    for (const auto & topic : topics) {
        getOrCreateBoolPublisher(topic)->publish(msg);
    }

    return {
        PipelineStatus::kSuccess,
        "Published support command to " + std::to_string(topics.size()) + " topic(s)"};
}

}  // namespace rm26_auto_up_bench
