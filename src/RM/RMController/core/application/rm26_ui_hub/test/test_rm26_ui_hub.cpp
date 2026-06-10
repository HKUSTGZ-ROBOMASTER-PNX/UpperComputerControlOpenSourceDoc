#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>

#include "rm26_ui_hub/application/rm26_chassis_control_source_ui.hpp"
#include "rm26_ui_hub/application/rm26_energy_unit_control_ui.hpp"
// #include "rm26_ui_hub/application/rm26_image_pitch_motor_ui.hpp"
#include "rm26_ui_hub/application/rm26_line_ui.hpp"
#include "rm26_ui_hub/application/rm26_master_slave_arm_ui.hpp"
#include "rm26_ui_hub/application/rm26_rotate_z_velocity_ui.hpp"
#include "rm26_ui_hub/application/rm26_string_topic_ui.hpp"
#include "rm26_ui_hub/application/rm26_gripper_state_ui.hpp"
#include "rm26_ui_hub/application/rm26_supporter_state_ui.hpp"
#include "rm_message/srv/get_current_chassis_control_source.hpp"
#include "rm_message/srv/set_current_chassis_control_source.hpp"
#include "rm_ui/srv/delete_layer.hpp"
#include "rm_ui/srv/delete_shape.hpp"
#include "rm_ui/srv/draw_shape.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace rm26_ui_hub
{
namespace
{

using namespace std::chrono_literals;

class FakeUiServiceNode : public rclcpp::Node
{
public:
    FakeUiServiceNode()
        : rclcpp::Node("fake_rm_ui_services")
    {
        draw_shape_service_ = this->create_service<rm_ui::srv::DrawShape>(
            "/rm_ui/draw_shape",
            [this](
                const std::shared_ptr<rm_ui::srv::DrawShape::Request> request,
                std::shared_ptr<rm_ui::srv::DrawShape::Response> response)
                {
                    ++draw_call_count_;
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        draw_history_.push_back(*request);
                        draw_count_by_shape_[charArrayToString(request->figure_name)]++;
                    }

                    if (draw_delay_ > 0ms) {
                        std::this_thread::sleep_for(draw_delay_);
                    }

                    const std::string shape_key = charArrayToString(request->figure_name);
                    bool should_fail_once = false;
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        auto it = fail_once_by_shape_.find(shape_key);
                        if (it != fail_once_by_shape_.end() && it->second) {
                            should_fail_once = true;
                            it->second = false;
                        }
                    }

                    response->success = !should_fail_once;
                    response->message = should_fail_once ? "conflict" : "ok";
                });

        delete_shape_service_ = this->create_service<rm_ui::srv::DeleteShape>(
            "/rm_ui/delete_shape",
            [this](
                const std::shared_ptr<rm_ui::srv::DeleteShape::Request> request,
                std::shared_ptr<rm_ui::srv::DeleteShape::Response> response)
                {
                    ++delete_shape_call_count_;
                    std::lock_guard<std::mutex> lock(mutex_);
                    delete_shape_history_.push_back(*request);
                    response->success = true;
                    response->message = "deleted";
                });

        delete_layer_service_ = this->create_service<rm_ui::srv::DeleteLayer>(
            "/rm_ui/delete_layer",
            [this](
                const std::shared_ptr<rm_ui::srv::DeleteLayer::Request> request,
                std::shared_ptr<rm_ui::srv::DeleteLayer::Response> response)
                {
                    ++delete_layer_call_count_;
                    std::lock_guard<std::mutex> lock(mutex_);
                    delete_layer_history_.push_back(*request);
                    response->success = true;
                    response->message = "deleted";
                });
    }

    void set_draw_delay(std::chrono::milliseconds delay)
    {
        draw_delay_ = delay;
    }

    void fail_next_draw_for_shape(const std::string & shape_key)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        fail_once_by_shape_[shape_key] = true;
    }

    size_t draw_call_count() const
    {
        return draw_call_count_.load();
    }

    size_t delete_shape_call_count() const
    {
        return delete_shape_call_count_.load();
    }

    size_t delete_layer_call_count() const
    {
        return delete_layer_call_count_.load();
    }

    size_t draw_count_for_shape(const std::string & shape_key) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = draw_count_by_shape_.find(shape_key);
        return it == draw_count_by_shape_.end() ? 0u : it->second;
    }

    std::vector<rm_ui::srv::DrawShape::Request> draw_history() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return draw_history_;
    }

    std::vector<rm_ui::srv::DeleteShape::Request> delete_shape_history() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return delete_shape_history_;
    }

private:
    mutable std::mutex mutex_;
    std::atomic<size_t> draw_call_count_{0};
    std::atomic<size_t> delete_shape_call_count_{0};
    std::atomic<size_t> delete_layer_call_count_{0};
    std::chrono::milliseconds draw_delay_{0};
    std::unordered_map<std::string, bool> fail_once_by_shape_;
    std::unordered_map<std::string, size_t> draw_count_by_shape_;
    std::vector<rm_ui::srv::DrawShape::Request> draw_history_;
    std::vector<rm_ui::srv::DeleteShape::Request> delete_shape_history_;
    std::vector<rm_ui::srv::DeleteLayer::Request> delete_layer_history_;
    rclcpp::Service<rm_ui::srv::DrawShape>::SharedPtr draw_shape_service_;
    rclcpp::Service<rm_ui::srv::DeleteShape>::SharedPtr delete_shape_service_;
    rclcpp::Service<rm_ui::srv::DeleteLayer>::SharedPtr delete_layer_service_;
};

class FakeChassisControlSourceServiceNode : public rclcpp::Node
{
public:
    FakeChassisControlSourceServiceNode()
        : rclcpp::Node("fake_chassis_control_source_service")
    {
        service_ = this->create_service<rm_message::srv::GetCurrentChassisControlSource>(
            "/test/get_current_chassis_control_source",
            [this](
                const std::shared_ptr<rm_message::srv::GetCurrentChassisControlSource::Request>
                request,
                std::shared_ptr<rm_message::srv::GetCurrentChassisControlSource::Response>
                response)
                {
                    (void)request;
                    ++call_count_;
                    if (response_delay_ > 0ms) {
                        std::this_thread::sleep_for(response_delay_);
                    }
                    std::lock_guard<std::mutex> lock(mutex_);
                    response->source = source_;
                });
    }

    void set_source(const std::string & source)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        source_ = source;
    }

    void set_response_delay(std::chrono::milliseconds delay)
    {
        response_delay_ = delay;
    }

    size_t call_count() const
    {
        return call_count_.load();
    }

private:
    mutable std::mutex mutex_;
    std::string source_{"REMOTE"};
    std::chrono::milliseconds response_delay_{0};
    std::atomic<size_t> call_count_{0};
    rclcpp::Service<rm_message::srv::GetCurrentChassisControlSource>::SharedPtr service_;
};

class FakeRotateZVelocityControlSourceServiceNode : public rclcpp::Node
{
public:
    FakeRotateZVelocityControlSourceServiceNode()
        : rclcpp::Node("fake_rotate_z_velocity_control_source_service")
    {
        get_service_ = this->create_service<rm_message::srv::GetCurrentChassisControlSource>(
            "/test/rotate_z/get_current_chassis_control_source",
            [this](
                const std::shared_ptr<rm_message::srv::GetCurrentChassisControlSource::Request>
                request,
                std::shared_ptr<rm_message::srv::GetCurrentChassisControlSource::Response>
                response)
                {
                    (void)request;
                    ++get_call_count_;
                    std::lock_guard<std::mutex> lock(mutex_);
                    response->source = current_source_;
                });

        set_service_ = this->create_service<rm_message::srv::SetCurrentChassisControlSource>(
            "/test/rotate_z/set_current_chassis_control_source",
            [this](
                const std::shared_ptr<rm_message::srv::SetCurrentChassisControlSource::Request>
                request,
                std::shared_ptr<rm_message::srv::SetCurrentChassisControlSource::Response>
                response)
                {
                    ++set_call_count_;
                    std::lock_guard<std::mutex> lock(mutex_);
                    requested_sources_.push_back(request->source);
                    response->success = set_success_;
                    response->message = set_success_ ? "ok" : "failed";
                    if (set_success_) {
                        current_source_ = request->source;
                    }
                    response->current_source =
                    override_current_source_.has_value() ?
                    *override_current_source_ :
                    current_source_;
                });
    }

    void set_current_source(const std::string & source)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        current_source_ = source;
    }

    void set_success(bool success)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        set_success_ = success;
    }

    void set_override_current_source(const std::string & source)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        override_current_source_ = source;
    }

    void clear_override_current_source()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        override_current_source_.reset();
    }

    size_t get_call_count() const
    {
        return get_call_count_.load();
    }

    size_t set_call_count() const
    {
        return set_call_count_.load();
    }

    std::vector<std::string> requested_sources() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return requested_sources_;
    }

    std::string current_source() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return current_source_;
    }

private:
    mutable std::mutex mutex_;
    std::string current_source_{"REMOTE"};
    bool set_success_{true};
    std::optional<std::string> override_current_source_;
    std::vector<std::string> requested_sources_;
    std::atomic<size_t> get_call_count_{0};
    std::atomic<size_t> set_call_count_{0};
    rclcpp::Service<rm_message::srv::GetCurrentChassisControlSource>::SharedPtr get_service_;
    rclcpp::Service<rm_message::srv::SetCurrentChassisControlSource>::SharedPtr set_service_;
};

class TestableMasterSlaveArmUI : public MasterSlaveArmUI
{
public:
    explicit TestableMasterSlaveArmUI(rclcpp::NodeOptions options = rclcpp::NodeOptions())
        : MasterSlaveArmUI(options)
    {
    }

    bool ui_services_ready() const
    {
        return draw_shape_client_->service_is_ready() &&
               delete_shape_client_->service_is_ready() &&
               delete_layer_client_->service_is_ready();
    }
};

class Rm26UiHubTest : public ::testing::Test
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

    void SetUp() override
    {
        fake_ui_node_ = std::make_shared<FakeUiServiceNode>();
        publisher_node_ = std::make_shared<rclcpp::Node>("rm26_ui_hub_test_publisher");

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("call_service_timeout", 5.0),
                    rclcpp::Parameter("wait_for_service_timeout", 1.0),
                    rclcpp::Parameter("time_out_s", 0.05),
                    rclcpp::Parameter("master_arm_joint_state_topic", "/test/master_joint_states"),
                    rclcpp::Parameter("slave_arm_joint_state_topic", "/test/slave_joint_states"),
                    rclcpp::Parameter("following_service_status_topic", "/test/following_status"),
                });
        dut_node_ = std::make_shared<TestableMasterSlaveArmUI>(options);

        master_publisher_ = publisher_node_->create_publisher<sensor_msgs::msg::JointState>(
            "/test/master_joint_states", 10);
        slave_publisher_ = publisher_node_->create_publisher<sensor_msgs::msg::JointState>(
            "/test/slave_joint_states", 10);
        following_publisher_ = publisher_node_->create_publisher<std_msgs::msg::Bool>(
            "/test/following_status", 10);

        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(fake_ui_node_);
        executor_->add_node(publisher_node_);
        executor_->add_node(dut_node_);
        executor_thread_ = std::thread([this]() {
                    executor_->spin();
                });

        ASSERT_TRUE(wait_until([this]() {
                    return master_publisher_->get_subscription_count() > 0u &&
                           slave_publisher_->get_subscription_count() > 0u &&
                           following_publisher_->get_subscription_count() > 0u;
                }));
        ASSERT_TRUE(wait_until([this]() {
                    return dut_node_->ui_services_ready();
                })) << "rm_ui services were not ready in DUT before test start";
        ASSERT_TRUE(wait_until([this]() {
                    return fake_ui_node_->draw_call_count() == 0u;
                })) << "unexpected draw request before supporter test input";
    }

    void TearDown() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }
        if (executor_) {
            executor_->remove_node(dut_node_);
            executor_->remove_node(publisher_node_);
            executor_->remove_node(fake_ui_node_);
        }
        executor_.reset();
        master_publisher_.reset();
        slave_publisher_.reset();
        following_publisher_.reset();
        dut_node_.reset();
        publisher_node_.reset();
        fake_ui_node_.reset();
    }

    sensor_msgs::msg::JointState make_joint_state(
        const std::vector<std::string> & names,
        const std::vector<double> & positions) const
    {
        sensor_msgs::msg::JointState msg;
        msg.name = names;
        msg.position = positions;
        return msg;
    }

    bool wait_until(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout = 1500ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return predicate();
    }

    std::shared_ptr<FakeUiServiceNode> fake_ui_node_;
    std::shared_ptr<rclcpp::Node> publisher_node_;
    std::shared_ptr<TestableMasterSlaveArmUI> dut_node_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr master_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr slave_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr following_publisher_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread executor_thread_;
};

TEST_F(Rm26UiHubTest, SingleThreadedExecutorProcessesDrawRequests)
{
    master_publisher_->publish(make_joint_state(
            DEFAULT_MASTER_JOINT_NAMES,
            {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7}));
    slave_publisher_->publish(make_joint_state(
            DEFAULT_SLAVE_JOINT_NAMES,
            {0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8}));
    std_msgs::msg::Bool following_msg;
    following_msg.data = true;
    following_publisher_->publish(following_msg);

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_call_count() >= 15u;
            })) << "draw_call_count=" << fake_ui_node_->draw_call_count();
}

TEST_F(Rm26UiHubTest, TimeoutCleanupDoesNotBlockSubsequentRequests)
{
    fake_ui_node_->set_draw_delay(1500ms);
    master_publisher_->publish(make_joint_state(
            DEFAULT_MASTER_JOINT_NAMES,
            {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7}));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_call_count() >= 1u;
            }));

    fake_ui_node_->set_draw_delay(0ms);
    master_publisher_->publish(make_joint_state(
            DEFAULT_MASTER_JOINT_NAMES,
            {0.3, 0.2, 0.1, 0.0, 0.1, 0.2, 0.3}));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_call_count() >= 8u;
            }, 6000ms));
}

TEST_F(Rm26UiHubTest, HighFrequencyInputCoalescesByShape)
{
    for (int i = 0; i < 10; ++i) {
        master_publisher_->publish(make_joint_state(
                DEFAULT_MASTER_JOINT_NAMES,
                {0.1 + i, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7}));
    }

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("RM0") >= 1u;
            }));
    EXPECT_LT(fake_ui_node_->draw_count_for_shape("RM0"), 10u);
}

TEST_F(Rm26UiHubTest, FailedDrawTriggersDeleteThenRetry)
{
    fake_ui_node_->fail_next_draw_for_shape("RM0");
    master_publisher_->publish(make_joint_state(
            DEFAULT_MASTER_JOINT_NAMES,
            {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7}));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->delete_shape_call_count() >= 1u;
            }));
    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("RM0") >= 2u;
            }));
}

class TestableSupporterStateUI : public SupporterStateUI
{
public:
    explicit TestableSupporterStateUI(rclcpp::NodeOptions options = rclcpp::NodeOptions())
        : SupporterStateUI(options)
    {
    }

    bool ui_services_ready() const
    {
        return draw_shape_client_->service_is_ready() &&
               delete_shape_client_->service_is_ready() &&
               delete_layer_client_->service_is_ready();
    }
};

class SupporterStateUITest : public ::testing::Test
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

    void SetUp() override
    {
        fake_ui_node_ = std::make_shared<FakeUiServiceNode>();
        publisher_node_ = std::make_shared<rclcpp::Node>("supporter_state_ui_test_publisher");

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("call_service_timeout", 1.0),
                    rclcpp::Parameter("wait_for_service_timeout", 1.0),
                    rclcpp::Parameter("time_out_s", 0.05),
                    rclcpp::Parameter("left_zero_topic", "/test/left_zero"),
                    rclcpp::Parameter("left_state_topic", "/test/left_state"),
                    rclcpp::Parameter("right_zero_topic", "/test/right_zero"),
                    rclcpp::Parameter("right_state_topic", "/test/right_state"),
                });
        dut_node_ = std::make_shared<TestableSupporterStateUI>(options);

        left_zero_publisher_ = publisher_node_->create_publisher<std_msgs::msg::Int8>(
            "/test/left_zero", 10);
        left_state_publisher_ = publisher_node_->create_publisher<std_msgs::msg::Int8>(
            "/test/left_state", 10);
        right_zero_publisher_ = publisher_node_->create_publisher<std_msgs::msg::Int8>(
            "/test/right_zero", 10);
        right_state_publisher_ = publisher_node_->create_publisher<std_msgs::msg::Int8>(
            "/test/right_state", 10);

        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(fake_ui_node_);
        executor_->add_node(publisher_node_);
        executor_->add_node(dut_node_);
        executor_thread_ = std::thread([this]() {
                    executor_->spin();
                });

        ASSERT_TRUE(wait_until([this]() {
                    return left_zero_publisher_->get_subscription_count() > 0u &&
                           left_state_publisher_->get_subscription_count() > 0u &&
                           right_zero_publisher_->get_subscription_count() > 0u &&
                           right_state_publisher_->get_subscription_count() > 0u;
                }));
        ASSERT_TRUE(wait_until([this]() {
                    return dut_node_->ui_services_ready();
                })) << "rm_ui services were not ready in DUT before test start";
    }

    void TearDown() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }
        if (executor_) {
            executor_->remove_node(dut_node_);
            executor_->remove_node(publisher_node_);
            executor_->remove_node(fake_ui_node_);
        }
        executor_.reset();
        left_zero_publisher_.reset();
        left_state_publisher_.reset();
        right_zero_publisher_.reset();
        right_state_publisher_.reset();
        dut_node_.reset();
        publisher_node_.reset();
        fake_ui_node_.reset();
    }

    bool wait_until(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout = 1500ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return predicate();
    }

    std_msgs::msg::Int8 make_int8_msg(int8_t value) const
    {
        std_msgs::msg::Int8 msg;
        msg.data = value;
        return msg;
    }

    std::shared_ptr<FakeUiServiceNode> fake_ui_node_;
    std::shared_ptr<rclcpp::Node> publisher_node_;
    std::shared_ptr<TestableSupporterStateUI> dut_node_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr left_zero_publisher_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr left_state_publisher_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr right_zero_publisher_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr right_state_publisher_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread executor_thread_;
};

TEST_F(SupporterStateUITest, PublishesOneDrawRequestPerSideForAllTopics)
{
    EXPECT_TRUE(wait_until([this]() {
                left_zero_publisher_->publish(make_int8_msg(1));
                left_state_publisher_->publish(make_int8_msg(0));
                right_zero_publisher_->publish(make_int8_msg(2));
                right_state_publisher_->publish(make_int8_msg(3));
                return fake_ui_node_->draw_count_for_shape("LSP") >= 1u &&
                       fake_ui_node_->draw_count_for_shape("RSP") >= 1u;
            })) << "draw_call_count=" << fake_ui_node_->draw_call_count();

    EXPECT_GE(fake_ui_node_->draw_count_for_shape("LSP"), 1u);
    EXPECT_GE(fake_ui_node_->draw_count_for_shape("RSP"), 1u);
    EXPECT_EQ(fake_ui_node_->draw_count_for_shape("LSZ"), 0u);
    EXPECT_EQ(fake_ui_node_->draw_count_for_shape("LSM"), 0u);
    EXPECT_EQ(fake_ui_node_->draw_count_for_shape("RSZ"), 0u);
    EXPECT_EQ(fake_ui_node_->draw_count_for_shape("RSM"), 0u);
}

TEST_F(SupporterStateUITest, InvalidValuesMapToUnknown)
{
    left_zero_publisher_->publish(make_int8_msg(99));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("LSP") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_unknown = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) == "LSP" && req.text == "L:Unknown") {
            found_unknown = true;
            break;
        }
    }
    EXPECT_TRUE(found_unknown) << "Expected LSP text to be 'L:Unknown' for invalid value 99";
}

TEST_F(SupporterStateUITest, ZeroStateTakesPriorityUntilZeroed)
{
    left_zero_publisher_->publish(make_int8_msg(2));
    left_state_publisher_->publish(make_int8_msg(2));

    EXPECT_TRUE(wait_until([this]() {
                const auto history = fake_ui_node_->draw_history();
                return std::any_of(history.begin(), history.end(), [](const auto & req) {
                    return charArrayToString(req.figure_name) == "LSP" &&
                           req.text == "L:Unzeroed";
                });
            }));
}

TEST_F(SupporterStateUITest, MotionStateIsShownAfterZeroed)
{
    left_state_publisher_->publish(make_int8_msg(2));
    left_zero_publisher_->publish(make_int8_msg(1));

    EXPECT_TRUE(wait_until([this]() {
                const auto history = fake_ui_node_->draw_history();
                return std::any_of(history.begin(), history.end(), [](const auto & req) {
                    return charArrayToString(req.figure_name) == "LSP" &&
                           req.text == "L:Rising";
                });
            }));
}

TEST_F(SupporterStateUITest, MotionStateIsHiddenUntilZeroStateArrives)
{
    left_state_publisher_->publish(make_int8_msg(2));

    EXPECT_TRUE(wait_until([this]() {
                const auto history = fake_ui_node_->draw_history();
                return std::any_of(history.begin(), history.end(), [](const auto & req) {
                    return charArrayToString(req.figure_name) == "LSP" &&
                           req.text == "L:Unknown";
                });
            }));

    const auto history = fake_ui_node_->draw_history();
    const bool found_rising = std::any_of(history.begin(), history.end(), [](const auto & req) {
                return charArrayToString(req.figure_name) == "LSP" &&
                       req.text == "L:Rising";
            });
    EXPECT_FALSE(found_rising);
}

TEST_F(SupporterStateUITest, ColorParametersAreRespected)
{
    left_zero_publisher_->publish(make_int8_msg(0));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("LSP") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_with_color = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) == "LSP" && req.color == 3) {
            found_with_color = true;
            break;
        }
    }
    EXPECT_TRUE(found_with_color)
        << "Expected LSP color to be 3 (left_zero_color default)";
}

class TestableStringTopicUI : public StringTopicUI
{
public:
    explicit TestableStringTopicUI(rclcpp::NodeOptions options = rclcpp::NodeOptions())
        : StringTopicUI(options)
    {
    }

    bool ui_services_ready() const
    {
        return draw_shape_client_->service_is_ready() &&
               delete_shape_client_->service_is_ready() &&
               delete_layer_client_->service_is_ready();
    }
};

class StringTopicUITest : public ::testing::Test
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

    void SetUp() override
    {
        fake_ui_node_ = std::make_shared<FakeUiServiceNode>();
        publisher_node_ = std::make_shared<rclcpp::Node>("string_topic_ui_test_publisher");

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("call_service_timeout", 1.0),
                    rclcpp::Parameter("wait_for_service_timeout", 1.0),
                    rclcpp::Parameter("time_out_s", 0.05),
                    rclcpp::Parameter("text_topic", "/test/string_text"),
                    rclcpp::Parameter("shape_name", "TXT"),
                    rclcpp::Parameter("base_x", 100),
                    rclcpp::Parameter("base_y", 200),
                    rclcpp::Parameter("character_baise_x", 11),
                    rclcpp::Parameter("character_baise_y", 12),
                    rclcpp::Parameter("color", 5),
                    rclcpp::Parameter("layer", 2),
                    rclcpp::Parameter("width", 3),
                    rclcpp::Parameter("font_size", 18),
                    rclcpp::Parameter("max_text_length", 8),
                });
        dut_node_ = std::make_shared<TestableStringTopicUI>(options);

        text_publisher_ = publisher_node_->create_publisher<std_msgs::msg::String>(
            "/test/string_text", 10);

        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(fake_ui_node_);
        executor_->add_node(publisher_node_);
        executor_->add_node(dut_node_);
        executor_thread_ = std::thread([this]() {
                    executor_->spin();
                });

        ASSERT_TRUE(wait_until([this]() {
                    return text_publisher_->get_subscription_count() > 0u;
                }));
        ASSERT_TRUE(wait_until([this]() {
                    return dut_node_->ui_services_ready();
                })) << "rm_ui services were not ready in DUT before test start";
    }

    void TearDown() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }
        if (executor_) {
            executor_->remove_node(dut_node_);
            executor_->remove_node(publisher_node_);
            executor_->remove_node(fake_ui_node_);
        }
        executor_.reset();
        text_publisher_.reset();
        dut_node_.reset();
        publisher_node_.reset();
        fake_ui_node_.reset();
    }

    bool wait_until(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout = 1500ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return predicate();
    }

    std_msgs::msg::String make_string_msg(const std::string & text) const
    {
        std_msgs::msg::String msg;
        msg.data = text;
        return msg;
    }

    std::shared_ptr<FakeUiServiceNode> fake_ui_node_;
    std::shared_ptr<rclcpp::Node> publisher_node_;
    std::shared_ptr<TestableStringTopicUI> dut_node_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr text_publisher_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread executor_thread_;
};

TEST_F(StringTopicUITest, DrawsStringMessageWithConfiguredParameters)
{
    text_publisher_->publish(make_string_msg("READY"));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("TXT") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_request = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) != "TXT") {
            continue;
        }
        found_request =
            req.figure_type == rm_ui::srv::DrawShape_Request::TYPE_STRING &&
            req.text == "READY" &&
            req.color == 5 &&
            req.layer == 2 &&
            req.font_size == 18 &&
            req.width == 3 &&
            req.start_x == 111 &&
            req.start_y == 212;
        if (found_request) {
            break;
        }
    }
    EXPECT_TRUE(found_request) << "Expected configured TXT draw request for READY";
}

TEST_F(StringTopicUITest, TruncatesTextToMaxTextLength)
{
    text_publisher_->publish(make_string_msg("1234567890"));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("TXT") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_truncated = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) == "TXT" && req.text == "12345678") {
            found_truncated = true;
            break;
        }
    }
    EXPECT_TRUE(found_truncated) << "Expected TXT text to be truncated to max_text_length";
}

TEST_F(StringTopicUITest, EmptyStringIsDrawnAsEmptyText)
{
    text_publisher_->publish(make_string_msg(""));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("TXT") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_empty = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) == "TXT" && req.text.empty()) {
            found_empty = true;
            break;
        }
    }
    EXPECT_TRUE(found_empty) << "Expected empty string to be drawn as empty text";
}

TEST_F(StringTopicUITest, RemovesNonPrintableAndNonAsciiCharacters)
{
    text_publisher_->publish(make_string_msg(
            std::string("A\tB\nC") +
            static_cast<char>(0x7f) +
            static_cast<char>(0xe4) +
            static_cast<char>(0xbd) +
            static_cast<char>(0xa0) +
            static_cast<char>(0xe5) +
            static_cast<char>(0xa5) +
            static_cast<char>(0xbd) +
            "D"));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("TXT") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_sanitized = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) == "TXT" && req.text == "ABCD") {
            found_sanitized = true;
            break;
        }
    }
    EXPECT_TRUE(found_sanitized)
        << "Expected non-printable and non-ASCII characters to be removed";
}

TEST_F(StringTopicUITest, HighFrequencyInputCoalescesToLatestText)
{
    for (int i = 0; i < 10; ++i) {
        text_publisher_->publish(make_string_msg("text" + std::to_string(i)));
    }
    text_publisher_->publish(make_string_msg("latest"));

    EXPECT_TRUE(wait_until([this]() {
                const auto history = fake_ui_node_->draw_history();
                for (const auto & req : history) {
                    if (charArrayToString(req.figure_name) == "TXT" && req.text == "latest") {
                        return true;
                    }
                }
                return false;
            }, 6000ms));
    EXPECT_LT(fake_ui_node_->draw_count_for_shape("TXT"), 12u);
}

class StringTopicUIConstructionTest : public ::testing::Test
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

TEST_F(StringTopicUIConstructionTest, RejectsInvalidShapeName)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
                rclcpp::Parameter("shape_name", "TOO_LONG"),
            });

    EXPECT_THROW({
                TestableStringTopicUI node(options);
            }, std::runtime_error);
}

TEST_F(StringTopicUIConstructionTest, RejectsNegativeMaxTextLength)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
                rclcpp::Parameter("max_text_length", -1),
            });

    EXPECT_THROW({
                TestableStringTopicUI node(options);
            }, std::runtime_error);
}

TEST_F(StringTopicUIConstructionTest, RejectsMaxTextLengthOverDrawShapeLimit)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
                rclcpp::Parameter("max_text_length", 31),
            });

    EXPECT_THROW({
                TestableStringTopicUI node(options);
            }, std::runtime_error);
}

class TestableChassisControlSourceUI : public ChassisControlSourceUI
{
public:
    explicit TestableChassisControlSourceUI(rclcpp::NodeOptions options = rclcpp::NodeOptions())
        : ChassisControlSourceUI(options)
    {
    }

    bool ui_services_ready() const
    {
        return draw_shape_client_->service_is_ready() &&
               delete_shape_client_->service_is_ready() &&
               delete_layer_client_->service_is_ready();
    }
};

class ChassisControlSourceUITest : public ::testing::Test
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

    void SetUp() override
    {
        fake_ui_node_ = std::make_shared<FakeUiServiceNode>();
        fake_source_node_ = std::make_shared<FakeChassisControlSourceServiceNode>();
        fake_source_node_->set_source(
            std::string("REMOTE\n") +
            static_cast<char>(0xe4) +
            static_cast<char>(0xbd) +
            static_cast<char>(0xa0) +
            static_cast<char>(0xe5) +
            static_cast<char>(0xa5) +
            static_cast<char>(0xbd) +
            "_SOURCE_TOO_LONG");

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("call_service_timeout", 1.0),
                    rclcpp::Parameter("wait_for_service_timeout", 1.0),
                    rclcpp::Parameter(
                        "service_name",
                        "/test/get_current_chassis_control_source"),
                    rclcpp::Parameter("query_period_s", 0.05),
                    rclcpp::Parameter("response_timeout_s", 0.5),
                    rclcpp::Parameter("shape_name", "CCS"),
                    rclcpp::Parameter("base_x", 100),
                    rclcpp::Parameter("base_y", 200),
                    rclcpp::Parameter("character_baise_x", 7),
                    rclcpp::Parameter("character_baise_y", 8),
                    rclcpp::Parameter("color", 5),
                    rclcpp::Parameter("unavailable_color", 3),
                    rclcpp::Parameter("layer", 2),
                    rclcpp::Parameter("width", 4),
                    rclcpp::Parameter("font_size", 18),
                    rclcpp::Parameter("text_prefix", "SRC:"),
                    rclcpp::Parameter("unavailable_text", "SRC:N/A"),
                    rclcpp::Parameter("timeout_text", "SRC:TIMEOUT"),
                    rclcpp::Parameter("max_text_length", 12),
                });
        dut_node_ = std::make_shared<TestableChassisControlSourceUI>(options);

        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(fake_ui_node_);
        executor_->add_node(dut_node_);
        source_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        source_executor_->add_node(fake_source_node_);
        executor_thread_ = std::thread([this]() {
                    executor_->spin();
                });
        source_executor_thread_ = std::thread([this]() {
                    source_executor_->spin();
                });

        ASSERT_TRUE(wait_until([this]() {
                    return dut_node_->ui_services_ready();
                })) << "rm_ui services were not ready in DUT before test start";
    }

    void TearDown() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (source_executor_) {
            source_executor_->cancel();
        }
        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }
        if (source_executor_thread_.joinable()) {
            source_executor_thread_.join();
        }
        if (executor_) {
            executor_->remove_node(dut_node_);
            executor_->remove_node(fake_ui_node_);
        }
        if (source_executor_) {
            source_executor_->remove_node(fake_source_node_);
        }
        executor_.reset();
        dut_node_.reset();
        fake_source_node_.reset();
        fake_ui_node_.reset();
    }

    bool wait_until(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout = 1500ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return predicate();
    }

    std::shared_ptr<FakeUiServiceNode> fake_ui_node_;
    std::shared_ptr<FakeChassisControlSourceServiceNode> fake_source_node_;
    std::shared_ptr<TestableChassisControlSourceUI> dut_node_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> source_executor_;
    std::thread executor_thread_;
    std::thread source_executor_thread_;
};

TEST_F(ChassisControlSourceUITest, DrawsSanitizedCurrentSourceWithConfiguredParameters)
{
    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("CCS") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_request = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) != "CCS") {
            continue;
        }
        found_request =
            req.figure_type == rm_ui::srv::DrawShape_Request::TYPE_STRING &&
            req.text == "SRC:REMOTE_S" &&
            req.color == 5 &&
            req.layer == 2 &&
            req.font_size == 18 &&
            req.width == 4 &&
            req.start_x == 107 &&
            req.start_y == 208;
        if (found_request) {
            break;
        }
    }
    EXPECT_TRUE(found_request) << "Expected sanitized chassis control source text";
}

class ChassisControlSourceUITimeoutTest : public ::testing::Test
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

    void SetUp() override
    {
        fake_ui_node_ = std::make_shared<FakeUiServiceNode>();
        fake_source_node_ = std::make_shared<FakeChassisControlSourceServiceNode>();
        fake_source_node_->set_response_delay(300ms);

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("call_service_timeout", 1.0),
                    rclcpp::Parameter("wait_for_service_timeout", 1.0),
                    rclcpp::Parameter(
                        "service_name",
                        "/test/get_current_chassis_control_source"),
                    rclcpp::Parameter("query_period_s", 0.05),
                    rclcpp::Parameter("response_timeout_s", 0.05),
                    rclcpp::Parameter("shape_name", "CCT"),
                    rclcpp::Parameter("unavailable_color", 3),
                    rclcpp::Parameter("timeout_text", "SRC:TIMEOUT"),
                });
        dut_node_ = std::make_shared<TestableChassisControlSourceUI>(options);

        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(fake_ui_node_);
        executor_->add_node(dut_node_);
        source_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        source_executor_->add_node(fake_source_node_);
        executor_thread_ = std::thread([this]() {
                    executor_->spin();
                });
        source_executor_thread_ = std::thread([this]() {
                    source_executor_->spin();
                });

        ASSERT_TRUE(wait_until([this]() {
                    return dut_node_->ui_services_ready();
                }));
    }

    void TearDown() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (source_executor_) {
            source_executor_->cancel();
        }
        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }
        if (source_executor_thread_.joinable()) {
            source_executor_thread_.join();
        }
        if (executor_) {
            executor_->remove_node(dut_node_);
            executor_->remove_node(fake_ui_node_);
        }
        if (source_executor_) {
            source_executor_->remove_node(fake_source_node_);
        }
    }

    bool wait_until(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout = 1500ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return predicate();
    }

    std::shared_ptr<FakeUiServiceNode> fake_ui_node_;
    std::shared_ptr<FakeChassisControlSourceServiceNode> fake_source_node_;
    std::shared_ptr<TestableChassisControlSourceUI> dut_node_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> source_executor_;
    std::thread executor_thread_;
    std::thread source_executor_thread_;
};

TEST_F(ChassisControlSourceUITimeoutTest, DrawsTimeoutFallback)
{
    EXPECT_TRUE(wait_until([this]() {
                const auto history = fake_ui_node_->draw_history();
                for (const auto & req : history) {
                    if (charArrayToString(req.figure_name) == "CCT" &&
                    req.text == "SRC:TIMEOUT" &&
                    req.color == 3)
                    {
                        return true;
                    }
                }
                return false;
            }, 3000ms));
}

class ChassisControlSourceUIConstructionTest : public ::testing::Test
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

TEST_F(ChassisControlSourceUIConstructionTest, RejectsOutOfRangeDrawShapeParameters)
{
    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("color", 9),
                });

        EXPECT_THROW({
                    TestableChassisControlSourceUI node(options);
                }, std::runtime_error);
    }

    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("layer", 10),
                });

        EXPECT_THROW({
                    TestableChassisControlSourceUI node(options);
                }, std::runtime_error);
    }

    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("base_x", 2040),
                    rclcpp::Parameter("character_baise_x", 20),
                });

        EXPECT_THROW({
                    TestableChassisControlSourceUI node(options);
                }, std::runtime_error);
    }
}

class TestableEnergyUnitControlUI : public EnergyUnitControlUI
{
public:
    explicit TestableEnergyUnitControlUI(rclcpp::NodeOptions options = rclcpp::NodeOptions())
        : EnergyUnitControlUI(options)
    {
    }

    bool ui_services_ready() const
    {
        return draw_shape_client_->service_is_ready() &&
               delete_shape_client_->service_is_ready() &&
               delete_layer_client_->service_is_ready();
    }
};

class FakeEnergyUnitTriggerServiceNode : public rclcpp::Node
{
public:
    FakeEnergyUnitTriggerServiceNode()
        : rclcpp::Node("fake_energy_unit_trigger_services")
    {
        place_a_service_ = createTriggerService("/test/place_a");
        get_a_service_ = createTriggerService("/test/get_a");
        place_b_service_ = createTriggerService("/test/place_b");
        get_b_service_ = createTriggerService("/test/get_b");
    }

    size_t call_count(const std::string & service_name) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = call_count_by_service_.find(service_name);
        return it == call_count_by_service_.end() ? 0u : it->second;
    }

private:
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr createTriggerService(
        const std::string & service_name)
    {
        return this->create_service<std_srvs::srv::Trigger>(
            service_name,
            [this, service_name](
                const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response)
                {
                    (void)request;
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        call_count_by_service_[service_name]++;
                    }
                    response->success = true;
                    response->message = "ok";
                });
    }

    mutable std::mutex mutex_;
    std::unordered_map<std::string, size_t> call_count_by_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr place_a_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr get_a_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr place_b_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr get_b_service_;
};

class EnergyUnitControlUITest : public ::testing::Test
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

    void SetUp() override
    {
        SetUpWithExtraParameters({});
    }

    void SetUpWithExtraParameters(const std::vector<rclcpp::Parameter> & extra_parameters)
    {
        fake_ui_node_ = std::make_shared<FakeUiServiceNode>();
        fake_service_node_ = std::make_shared<FakeEnergyUnitTriggerServiceNode>();
        io_node_ = std::make_shared<rclcpp::Node>("energy_unit_control_ui_test_io");

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        std::vector<rclcpp::Parameter> parameters{
            rclcpp::Parameter("call_service_timeout", 1.0),
            rclcpp::Parameter("wait_for_service_timeout", 1.0),
            rclcpp::Parameter("target_scroll_button_topic", "/test/scroll"),
            rclcpp::Parameter("op1_button_topic", "/test/op1"),
            rclcpp::Parameter("op2_button_topic", "/test/op2"),
            rclcpp::Parameter("target_scroll_button_name", "S"),
            rclcpp::Parameter("op1_button_name", "A"),
            rclcpp::Parameter("op2_button_name", "B"),
            rclcpp::Parameter("target_names", std::vector<std::string>{"I0", "I1"}),
            rclcpp::Parameter("place_trigger_service", std::vector<std::string>{
                        "/test/place_a",
                        "/test/place_b"}),
            rclcpp::Parameter("get_trigger_service", std::vector<std::string>{
                        "/test/get_a",
                        "/test/get_b"}),
            rclcpp::Parameter("info_shape_name", "EUI"),
            rclcpp::Parameter("hint_shape_name", "EUH"),
            rclcpp::Parameter("mode_label", "Inside"),
            rclcpp::Parameter("op1_name", "Place"),
            rclcpp::Parameter("op2_name", "Get"),
            rclcpp::Parameter("info_base_x", 100),
            rclcpp::Parameter("info_base_y", 200),
            rclcpp::Parameter("hint_base_x", 100),
            rclcpp::Parameter("hint_base_y", 230),
            rclcpp::Parameter("render_frequency_hz", 20.0),
            rclcpp::Parameter("wait_for_service_timeout_s", 0.5),
            rclcpp::Parameter("service_response_timeout_s", 1.0),
        };
        parameters.insert(parameters.end(), extra_parameters.begin(), extra_parameters.end());
        options.parameter_overrides(parameters);
        dut_node_ = std::make_shared<TestableEnergyUnitControlUI>(options);

        scroll_publisher_ = io_node_->create_publisher<std_msgs::msg::Bool>("/test/scroll", 10);
        op1_publisher_ = io_node_->create_publisher<std_msgs::msg::Bool>("/test/op1", 10);
        op2_publisher_ = io_node_->create_publisher<std_msgs::msg::Bool>("/test/op2", 10);

        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(fake_ui_node_);
        executor_->add_node(fake_service_node_);
        executor_->add_node(io_node_);
        executor_->add_node(dut_node_);
        executor_thread_ = std::thread([this]() {
                    executor_->spin();
                });

        ASSERT_TRUE(wait_until([this]() {
                    return dut_node_->ui_services_ready();
                }));
        ASSERT_TRUE(wait_until([this]() {
                    return scroll_publisher_->get_subscription_count() > 0u &&
                           op1_publisher_->get_subscription_count() > 0u &&
                           op2_publisher_->get_subscription_count() > 0u;
                }));
    }

    void TearDown() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }
        if (executor_) {
            executor_->remove_node(dut_node_);
            executor_->remove_node(io_node_);
            executor_->remove_node(fake_service_node_);
            executor_->remove_node(fake_ui_node_);
        }
        executor_.reset();
        scroll_publisher_.reset();
        op1_publisher_.reset();
        op2_publisher_.reset();
        dut_node_.reset();
        io_node_.reset();
        fake_service_node_.reset();
        fake_ui_node_.reset();
    }

    bool wait_until(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout = 1500ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return predicate();
    }

    void publishBool(
        const rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr & publisher,
        bool value)
    {
        std_msgs::msg::Bool msg;
        msg.data = value;
        publisher->publish(msg);
    }

    std::optional<std::string> latestTextForShape(const std::string & shape_name) const
    {
        const auto history = fake_ui_node_->draw_history();
        for (auto it = history.rbegin(); it != history.rend(); ++it) {
            if (charArrayToString(it->figure_name) == shape_name &&
                it->figure_type == rm_ui::srv::DrawShape_Request::TYPE_STRING)
            {
                return it->text;
            }
        }
        return std::nullopt;
    }

    std::shared_ptr<FakeUiServiceNode> fake_ui_node_;
    std::shared_ptr<FakeEnergyUnitTriggerServiceNode> fake_service_node_;
    std::shared_ptr<rclcpp::Node> io_node_;
    std::shared_ptr<TestableEnergyUnitControlUI> dut_node_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr scroll_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr op1_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr op2_publisher_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread executor_thread_;
};

TEST_F(EnergyUnitControlUITest, DrawsTwoLineStatus)
{
    EXPECT_TRUE(wait_until([this]() {
                const auto history = fake_ui_node_->draw_history();
                bool found_info = false;
                bool found_hint = false;
                for (const auto & req : history) {
                    if (charArrayToString(req.figure_name) == "EUI" &&
                    req.text == "Inside I0 Place/Get")
                    {
                        found_info = true;
                    }
                    if (charArrayToString(req.figure_name) == "EUH" &&
                    req.text == "T:S OP1:A OP2:B")
                    {
                        found_hint = true;
                    }
                }
                return found_info && found_hint;
            }, 4000ms));
}

TEST_F(EnergyUnitControlUITest, OperationButtonsUseRisingEdgeForServiceCalls)
{
    publishBool(op1_publisher_, true);
    publishBool(op1_publisher_, true);

    EXPECT_TRUE(wait_until([this]() {
                return fake_service_node_->call_count("/test/place_a") >= 1u;
            }));
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(fake_service_node_->call_count("/test/place_a"), 1u);

    publishBool(op1_publisher_, false);
    publishBool(op1_publisher_, true);
    EXPECT_TRUE(wait_until([this]() {
                return fake_service_node_->call_count("/test/place_a") >= 2u;
            }));
}

TEST_F(EnergyUnitControlUITest, ScrollButtonUsesRisingEdgeToSelectNextTarget)
{
    publishBool(scroll_publisher_, true);
    publishBool(scroll_publisher_, true);

    EXPECT_TRUE(wait_until([this]() {
                return latestTextForShape("EUI") ==
                       std::optional<std::string>("Inside I1 Place/Get");
            }));
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(
        latestTextForShape("EUI"),
        std::optional<std::string>("Inside I1 Place/Get"));

    publishBool(scroll_publisher_, false);
    publishBool(scroll_publisher_, true);
    EXPECT_TRUE(wait_until([this]() {
                return latestTextForShape("EUI") ==
                       std::optional<std::string>("Inside I0 Place/Get");
            }));
}

class EnergyUnitControlUITriggerModeTest : public EnergyUnitControlUITest
{
protected:
    void SetUp() override
    {
        SetUpWithExtraParameters({
                    rclcpp::Parameter("is_button_op1_trigger", true),
                });
    }
};

TEST_F(EnergyUnitControlUITriggerModeTest, TriggerModeRunsEveryTrueMessage)
{
    publishBool(op1_publisher_, true);
    EXPECT_TRUE(wait_until([this]() {
                return fake_service_node_->call_count("/test/place_a") >= 1u;
            }));
    publishBool(op1_publisher_, true);

    EXPECT_TRUE(wait_until([this]() {
                return fake_service_node_->call_count("/test/place_a") >= 2u;
            }));
}

class EnergyUnitControlUIEmptyTargetsTest : public EnergyUnitControlUITest
{
protected:
    void SetUp() override
    {
        SetUpWithExtraParameters({
                    rclcpp::Parameter("target_names", std::vector<std::string>{}),
                    rclcpp::Parameter("place_trigger_service", std::vector<std::string>{}),
                    rclcpp::Parameter("get_trigger_service", std::vector<std::string>{}),
                    rclcpp::Parameter("no_target_text", "NONE"),
                });
    }
};

TEST_F(EnergyUnitControlUIEmptyTargetsTest, DrawsNoTargetText)
{
    EXPECT_TRUE(wait_until([this]() {
                return latestTextForShape("EUI") ==
                       std::optional<std::string>("Inside NONE Place/Get");
            }));
}

TEST_F(EnergyUnitControlUITest, ScrollCyclesTargets)
{
    publishBool(scroll_publisher_, true);
    EXPECT_TRUE(wait_until([this]() {
                return latestTextForShape("EUI") ==
                       std::optional<std::string>("Inside I1 Place/Get");
            }));

    publishBool(scroll_publisher_, false);
    publishBool(scroll_publisher_, true);
    EXPECT_TRUE(wait_until([this]() {
                return latestTextForShape("EUI") ==
                       std::optional<std::string>("Inside I0 Place/Get");
            }));
}

TEST_F(EnergyUnitControlUITest, Op2CallsGetServiceForSelectedTarget)
{
    publishBool(scroll_publisher_, true);
    EXPECT_TRUE(wait_until([this]() {
                return latestTextForShape("EUI") ==
                       std::optional<std::string>("Inside I1 Place/Get");
            }));

    publishBool(op2_publisher_, true);
    EXPECT_TRUE(wait_until([this]() {
                return fake_service_node_->call_count("/test/get_b") >= 1u;
            }));
}

class EnergyUnitControlUIConstructionTest : public ::testing::Test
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

TEST_F(EnergyUnitControlUIConstructionTest, RejectsMismatchedInsideParameters)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
                rclcpp::Parameter("target_names", std::vector<std::string>{"A", "B"}),
                rclcpp::Parameter("place_trigger_service", std::vector<std::string>{"/place"}),
                rclcpp::Parameter("get_trigger_service", std::vector<std::string>{"/get",
                                                                                  "/get_b"}),
            });

    EXPECT_THROW({
                TestableEnergyUnitControlUI node(options);
            }, std::runtime_error);
}

class TestableGripperStateUI : public GripperStateUI
{
public:
    explicit TestableGripperStateUI(rclcpp::NodeOptions options = rclcpp::NodeOptions())
        : GripperStateUI(options)
    {
    }

    bool ui_services_ready() const
    {
        return draw_shape_client_->service_is_ready() &&
               delete_shape_client_->service_is_ready() &&
               delete_layer_client_->service_is_ready();
    }
};

class GripperStateUITest : public ::testing::Test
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

    void SetUp() override
    {
        fake_ui_node_ = std::make_shared<FakeUiServiceNode>();
        publisher_node_ = std::make_shared<rclcpp::Node>("gripper_state_ui_test_publisher");

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("call_service_timeout", 1.0),
                    rclcpp::Parameter("wait_for_service_timeout", 1.0),
                    rclcpp::Parameter("time_out_s", 0.05),
                    rclcpp::Parameter("state_topic", "/test/gripper_state"),
                    rclcpp::Parameter("shape_name", "GRP"),
                });
        dut_node_ = std::make_shared<TestableGripperStateUI>(options);

        state_publisher_ = publisher_node_->create_publisher<std_msgs::msg::Int8>(
            "/test/gripper_state", 10);

        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(fake_ui_node_);
        executor_->add_node(publisher_node_);
        executor_->add_node(dut_node_);
        executor_thread_ = std::thread([this]() {
                    executor_->spin();
                });

        ASSERT_TRUE(wait_until([this]() {
                    return state_publisher_->get_subscription_count() > 0u;
                }));
        ASSERT_TRUE(wait_until([this]() {
                    return dut_node_->ui_services_ready();
                })) << "rm_ui services were not ready in DUT before test start";
    }

    void TearDown() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }
        if (executor_) {
            executor_->remove_node(dut_node_);
            executor_->remove_node(publisher_node_);
            executor_->remove_node(fake_ui_node_);
        }
        executor_.reset();
        state_publisher_.reset();
        dut_node_.reset();
        publisher_node_.reset();
        fake_ui_node_.reset();
    }

    bool wait_until(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout = 1500ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return predicate();
    }

    std_msgs::msg::Int8 make_int8_msg(int8_t value) const
    {
        std_msgs::msg::Int8 msg;
        msg.data = value;
        return msg;
    }

    std::shared_ptr<FakeUiServiceNode> fake_ui_node_;
    std::shared_ptr<rclcpp::Node> publisher_node_;
    std::shared_ptr<TestableGripperStateUI> dut_node_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr state_publisher_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread executor_thread_;
};

TEST_F(GripperStateUITest, DrawsEachGripperStateAsMappedText)
{
    const int8_t states[] = {0, 1, 2, 3};
    for (const int8_t s : states) {
        const size_t before = fake_ui_node_->draw_count_for_shape("GRP");
        state_publisher_->publish(make_int8_msg(s));
        EXPECT_TRUE(wait_until([this, before]() {
                    return fake_ui_node_->draw_count_for_shape("GRP") > before;
                })) << "draw_count_for_shape(GRP) did not increase for state " << static_cast<int>(s);
    }

    const auto history = fake_ui_node_->draw_history();
    bool found_0 = false, found_1 = false, found_2 = false, found_3 = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) != "GRP") {
            continue;
        }
        if (req.text == "已打开") {
            found_0 = true;
        }
        if (req.text == "打开中") {
            found_1 = true;
        }
        if (req.text == "已闭合") {
            found_2 = true;
        }
        if (req.text == "闭合中") {
            found_3 = true;
        }
    }
    EXPECT_TRUE(found_0) << "Expected GRP text to be '已打开' for state 0";
    EXPECT_TRUE(found_1) << "Expected GRP text to be '打开中' for state 1";
    EXPECT_TRUE(found_2) << "Expected GRP text to be '已闭合' for state 2";
    EXPECT_TRUE(found_3) << "Expected GRP text to be '闭合中' for state 3";
}

TEST_F(GripperStateUITest, InvalidValueMapsToUnknown)
{
    state_publisher_->publish(make_int8_msg(99));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("GRP") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_unknown = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) == "GRP" && req.text == "未知") {
            found_unknown = true;
            break;
        }
    }
    EXPECT_TRUE(found_unknown) << "Expected GRP text to be '未知' for invalid value 99";
}

TEST_F(GripperStateUITest, HighFrequencyInputCoalescesToLatestState)
{
    for (int8_t i = 0; i < 10; ++i) {
        state_publisher_->publish(make_int8_msg(i % 4));
    }
    state_publisher_->publish(make_int8_msg(2));

    EXPECT_TRUE(wait_until([this]() {
                const auto history = fake_ui_node_->draw_history();
                for (const auto & req : history) {
                    if (charArrayToString(req.figure_name) == "GRP" && req.text == "已闭合") {
                        return true;
                    }
                }
                return false;
            }, 6000ms));
    EXPECT_LT(fake_ui_node_->draw_count_for_shape("GRP"), 12u);
}

TEST_F(GripperStateUITest, ColorAndPositionParametersAreRespected)
{
    state_publisher_->publish(make_int8_msg(0));

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("GRP") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_with_params = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) != "GRP") {
            continue;
        }
        found_with_params =
            req.figure_type == rm_ui::srv::DrawShape_Request::TYPE_STRING &&
            req.color == 1 &&
            req.layer == 0 &&
            req.font_size == 20 &&
            req.width == 4;
        if (found_with_params) {
            break;
        }
    }
    EXPECT_TRUE(found_with_params)
        << "Expected GRP draw request with default color=1, layer=0, font_size=20, width=4";
}

class GripperStateUIConstructionTest : public ::testing::Test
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

TEST_F(GripperStateUIConstructionTest, RejectsInvalidShapeName)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
                rclcpp::Parameter("shape_name", "TOO_LONG"),
            });

    EXPECT_THROW({
                TestableGripperStateUI node(options);
            }, std::runtime_error);
}

class TestableLineUI : public LineUI
{
public:
    explicit TestableLineUI(rclcpp::NodeOptions options = rclcpp::NodeOptions())
        : LineUI(options)
    {
    }

    bool ui_services_ready() const
    {
        return draw_shape_client_->service_is_ready() &&
               delete_shape_client_->service_is_ready() &&
               delete_layer_client_->service_is_ready();
    }
};

class LineUITest : public ::testing::Test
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

    void SetUp() override
    {
        fake_ui_node_ = std::make_shared<FakeUiServiceNode>();

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("call_service_timeout", 1.0),
                    rclcpp::Parameter("wait_for_service_timeout", 1.0),
                    rclcpp::Parameter("time_out_s", 0.05),
                    rclcpp::Parameter("shape_name", "LN1"),
                    rclcpp::Parameter("start_x", 7),
                    rclcpp::Parameter("start_y", 8),
                    rclcpp::Parameter("end_x", 10),
                    rclcpp::Parameter("end_y", 11),
                    rclcpp::Parameter("color", 3),
                    rclcpp::Parameter("layer", 2),
                    rclcpp::Parameter("width", 6),
                });
        dut_node_ = std::make_shared<TestableLineUI>(options);

        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(fake_ui_node_);
        executor_->add_node(dut_node_);
    }

    void start_executor()
    {
        executor_thread_ = std::thread([this]() {
                    executor_->spin();
                });

        ASSERT_TRUE(wait_until([this]() {
                    return dut_node_->ui_services_ready();
                })) << "rm_ui services were not ready in DUT before test start";
    }

    void TearDown() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }
        if (executor_) {
            executor_->remove_node(dut_node_);
            executor_->remove_node(fake_ui_node_);
        }
        executor_.reset();
        dut_node_.reset();
        fake_ui_node_.reset();
    }

    bool wait_until(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout = 1500ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return predicate();
    }

    std::shared_ptr<FakeUiServiceNode> fake_ui_node_;
    std::shared_ptr<TestableLineUI> dut_node_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread executor_thread_;
};

TEST_F(LineUITest, DrawsConfiguredLineOnce)
{
    start_executor();

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("LN1") >= 1u;
            }));

    const auto history = fake_ui_node_->draw_history();
    bool found_line = false;
    for (const auto & req : history) {
        if (charArrayToString(req.figure_name) != "LN1") {
            continue;
        }
        found_line =
            req.figure_type == rm_ui::srv::DrawShape_Request::TYPE_LINE &&
            req.color == 3 &&
            req.layer == 2 &&
            req.width == 6 &&
            req.start_x == 7 &&
            req.start_y == 8 &&
            req.end_x == 10 &&
            req.end_y == 11;
        if (found_line) {
            break;
        }
    }
    EXPECT_TRUE(found_line) << "Expected configured LN1 line draw request";

    std::this_thread::sleep_for(150ms);
    EXPECT_EQ(fake_ui_node_->draw_count_for_shape("LN1"), 1u);
}

TEST_F(LineUITest, FailedDrawTriggersDeleteThenRetryByDefault)
{
    fake_ui_node_->fail_next_draw_for_shape("LN1");
    start_executor();

    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->delete_shape_call_count() >= 1u;
            }));
    EXPECT_TRUE(wait_until([this]() {
                return fake_ui_node_->draw_count_for_shape("LN1") >= 2u;
            }));
}

class LineUIConstructionTest : public ::testing::Test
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

TEST_F(LineUIConstructionTest, RejectsInvalidParameters)
{
    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("shape_name", "TOO_LONG"),
                });

        EXPECT_THROW({
                    TestableLineUI node(options);
                }, std::runtime_error);
    }

    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("end_x", 2048),
                });

        EXPECT_THROW({
                    TestableLineUI node(options);
                }, std::runtime_error);
    }

    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("color", 9),
                });

        EXPECT_THROW({
                    TestableLineUI node(options);
                }, std::runtime_error);
    }
}

class TestableRotateZVelocityUI : public RotateZVelocityUI
{
public:
    explicit TestableRotateZVelocityUI(rclcpp::NodeOptions options = rclcpp::NodeOptions())
        : RotateZVelocityUI(options)
    {
    }

    bool ui_services_ready() const
    {
        return draw_shape_client_->service_is_ready() &&
               delete_shape_client_->service_is_ready() &&
               delete_layer_client_->service_is_ready();
    }
};

class RotateZVelocityUITest : public ::testing::Test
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

    void SetUp() override
    {
        SetUpWithExtraParameters({});
    }

    void SetUpWithExtraParameters(const std::vector<rclcpp::Parameter> & extra_parameters)
    {
        fake_ui_node_ = std::make_shared<FakeUiServiceNode>();
        fake_source_node_ = std::make_shared<FakeRotateZVelocityControlSourceServiceNode>();
        io_node_ = std::make_shared<rclcpp::Node>("rotate_z_velocity_ui_test_io");

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        std::vector<rclcpp::Parameter> parameters{
            rclcpp::Parameter("call_service_timeout", 1.0),
            rclcpp::Parameter("wait_for_service_timeout", 1.0),
            rclcpp::Parameter("input_topic", "/test/rotate_z/input"),
            rclcpp::Parameter("velocity_topic", "/test/rotate_z/cmd_vel"),
            rclcpp::Parameter("z_velocity", 1.25),
            rclcpp::Parameter("publish_rate_hz", 50.0),
            rclcpp::Parameter("service_response_timeout_s", 0.5),
            rclcpp::Parameter("service_retry_period_s", 0.05),
            rclcpp::Parameter(
                "get_current_chassis_control_source_service_name",
                "/test/rotate_z/get_current_chassis_control_source"),
            rclcpp::Parameter(
                "set_current_chassis_control_source_service_name",
                "/test/rotate_z/set_current_chassis_control_source"),
            rclcpp::Parameter("shape_name", "RTZ"),
            rclcpp::Parameter("render_frequency_hz", 20.0),
        };
        parameters.insert(parameters.end(), extra_parameters.begin(), extra_parameters.end());
        options.parameter_overrides(parameters);
        dut_node_ = std::make_shared<TestableRotateZVelocityUI>(options);

        input_publisher_ = io_node_->create_publisher<std_msgs::msg::Bool>(
            "/test/rotate_z/input",
            10);
        velocity_subscription_ =
            io_node_->create_subscription<geometry_msgs::msg::TwistStamped>(
            "/test/rotate_z/cmd_vel",
            10,
            [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                    std::lock_guard<std::mutex> lock(twist_mutex_);
                    twist_history_.push_back(*msg);
                });

        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(fake_ui_node_);
        executor_->add_node(fake_source_node_);
        executor_->add_node(io_node_);
        executor_->add_node(dut_node_);
        executor_thread_ = std::thread([this]() {
                    executor_->spin();
                });

        ASSERT_TRUE(wait_until([this]() {
                    return dut_node_->ui_services_ready();
                }));
        ASSERT_TRUE(wait_until([this]() {
                    return input_publisher_->get_subscription_count() > 0u &&
                           velocity_subscription_->get_publisher_count() > 0u;
                }));
    }

    void TearDown() override
    {
        if (executor_) {
            executor_->cancel();
        }
        if (executor_thread_.joinable()) {
            executor_thread_.join();
        }
        if (executor_) {
            executor_->remove_node(dut_node_);
            executor_->remove_node(io_node_);
            executor_->remove_node(fake_source_node_);
            executor_->remove_node(fake_ui_node_);
        }
        executor_.reset();
        velocity_subscription_.reset();
        input_publisher_.reset();
        dut_node_.reset();
        io_node_.reset();
        fake_source_node_.reset();
        fake_ui_node_.reset();
    }

    bool wait_until(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout = 1500ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return predicate();
    }

    void publishBool(bool value)
    {
        std_msgs::msg::Bool msg;
        msg.data = value;
        input_publisher_->publish(msg);
    }

    std::vector<geometry_msgs::msg::TwistStamped> twist_history() const
    {
        std::lock_guard<std::mutex> lock(twist_mutex_);
        return twist_history_;
    }

    bool hasNonZeroAngularZ() const
    {
        const auto history = twist_history();
        return std::any_of(history.begin(), history.end(), [](const auto & msg) {
                    return std::abs(msg.twist.angular.z - 1.25) < 1e-6;
                });
    }

    bool hasZeroAngularZAfter(size_t index) const
    {
        const auto history = twist_history();
        if (history.size() <= index) {
            return false;
        }
        return std::any_of(history.begin() + static_cast<std::ptrdiff_t>(index), history.end(),
                   [](const auto & msg) {
                    return std::abs(msg.twist.angular.z) < 1e-6;
                });
    }

    bool hasStatusText(const std::string & expected_text) const
    {
        const auto history = fake_ui_node_->draw_history();
        return std::any_of(history.begin(), history.end(), [&expected_text](const auto & req) {
                    return charArrayToString(req.figure_name) == "RTZ" &&
                           req.figure_type == rm_ui::srv::DrawShape_Request::TYPE_STRING &&
                           req.text == expected_text;
                });
    }

    size_t requestedSourceCount(const std::string & source) const
    {
        const auto requested_sources = fake_source_node_->requested_sources();
        return static_cast<size_t>(std::count(
                   requested_sources.begin(),
                   requested_sources.end(),
                   source));
    }

    std::shared_ptr<FakeUiServiceNode> fake_ui_node_;
    std::shared_ptr<FakeRotateZVelocityControlSourceServiceNode> fake_source_node_;
    std::shared_ptr<rclcpp::Node> io_node_;
    std::shared_ptr<TestableRotateZVelocityUI> dut_node_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr input_publisher_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_subscription_;
    mutable std::mutex twist_mutex_;
    std::vector<geometry_msgs::msg::TwistStamped> twist_history_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread executor_thread_;
};

TEST_F(RotateZVelocityUITest, TrueHoldSwitchesSourcePublishesAndRestoresOnFalse)
{
    publishBool(true);

    EXPECT_TRUE(wait_until([this]() {
                return requestedSourceCount("/test/rotate_z/cmd_vel") >= 1u;
            }));
    EXPECT_TRUE(wait_until([this]() {
                return hasNonZeroAngularZ();
            }));
    EXPECT_TRUE(wait_until([this]() {
                return hasStatusText("Rotate:ACTIVE");
            }));

    const size_t stop_start_index = twist_history().size();
    publishBool(false);

    EXPECT_TRUE(wait_until([this]() {
                return requestedSourceCount("REMOTE") >= 1u;
            }));
    EXPECT_TRUE(wait_until([this]() {
                return fake_source_node_->current_source() == "REMOTE";
            }));
    EXPECT_TRUE(wait_until([this, stop_start_index]() {
                return hasZeroAngularZAfter(stop_start_index);
            }));
}

TEST_F(RotateZVelocityUITest, DoesNotPublishNonZeroVelocityWhenSetSourceFails)
{
    fake_source_node_->set_success(false);

    publishBool(true);

    EXPECT_TRUE(wait_until([this]() {
                return fake_source_node_->set_call_count() >= 1u;
            }));
    EXPECT_TRUE(wait_until([this]() {
                return hasStatusText("Rotate:ERROR");
            }));
    std::this_thread::sleep_for(150ms);
    EXPECT_FALSE(hasNonZeroAngularZ());
}

class RotateZVelocityUIToggleTest : public RotateZVelocityUITest
{
protected:
    void SetUp() override
    {
        SetUpWithExtraParameters({
                    rclcpp::Parameter("activation_mode", "rising_toggle"),
                });
    }
};

TEST_F(RotateZVelocityUIToggleTest, RisingEdgeTogglesActiveState)
{
    publishBool(true);

    EXPECT_TRUE(wait_until([this]() {
                return hasNonZeroAngularZ();
            }));
    EXPECT_TRUE(wait_until([this]() {
                return requestedSourceCount("/test/rotate_z/cmd_vel") >= 1u;
            }));

    publishBool(true);
    publishBool(false);
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(requestedSourceCount("REMOTE"), 0u);

    const size_t stop_start_index = twist_history().size();
    publishBool(true);

    EXPECT_TRUE(wait_until([this]() {
                return requestedSourceCount("REMOTE") >= 1u;
            }));
    EXPECT_TRUE(wait_until([this, stop_start_index]() {
                return hasZeroAngularZAfter(stop_start_index);
            }));
}

class RotateZVelocityUIConstructionTest : public ::testing::Test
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

TEST_F(RotateZVelocityUIConstructionTest, RejectsInvalidParameters)
{
    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("activation_mode", "pressed"),
                });

        EXPECT_THROW({
                    TestableRotateZVelocityUI node(options);
                }, std::runtime_error);
    }

    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("publish_rate_hz", 0.0),
                });

        EXPECT_THROW({
                    TestableRotateZVelocityUI node(options);
                }, std::runtime_error);
    }

    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("service_retry_period_s", 0.0),
                });

        EXPECT_THROW({
                    TestableRotateZVelocityUI node(options);
                }, std::runtime_error);
    }

    {
        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides({
                    rclcpp::Parameter("shape_name", "LONG"),
                });

        EXPECT_THROW({
                    TestableRotateZVelocityUI node(options);
                }, std::runtime_error);
    }
}

} // namespace
} // namespace rm26_ui_hub
