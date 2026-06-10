// Copyright 2026 pnx
// Licensed under the MIT License.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "rm26_energy_unit_pap/rm26_energy_unit_pap.hpp"

namespace rm26_energy_unit_pap
{
namespace
{

using namespace std::chrono_literals;

std::filesystem::path makeTempDir()
{
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    auto dir = std::filesystem::temp_directory_path() /
        ("rm26_energy_unit_pap_test_" + std::to_string(stamp));
    std::filesystem::create_directories(dir);
    return dir;
}

void writeFile(const std::filesystem::path & path, const std::string & content)
{
    std::ofstream output(path);
    if (!output) {
        throw std::runtime_error("Failed to open test file for writing: " + path.string());
    }
    output << content;
}

std::string validTrajectoryYaml(double final_position = 1.0, double last_time = 0.01)
{
    std::ostringstream oss;
    oss << "format_version: 1\n"
        << "joint_names: [j0, j1]\n"
        << "points:\n"
        << "  - time_from_start: 0.0\n"
        << "    positions: [0.0, 0.0]\n"
        << "    velocities: [0.0, 0.0]\n"
        << "  - time_from_start: " << last_time << "\n"
        << "    positions: [" << final_position << ", " << final_position + 0.5 << "]\n";
    return oss.str();
}

bool waitFor(const std::function<bool()> & predicate, std::chrono::milliseconds timeout)
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) {
            return true;
        }
        std::this_thread::sleep_for(5ms);
    }
    return predicate();
}

class Rm26EnergyUnitPapTest : public ::testing::Test
{
protected:
    using Trigger = std_srvs::srv::Trigger;

    struct Event
    {
        std::string type;
        std::vector<std::string> joint_names;
        std::vector<double> positions;
        std::size_t points_size{0U};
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
        temp_dir_ = makeTempDir();
        move_file_ = temp_dir_ / "move.yaml";
        take_out_file_ = temp_dir_ / "take_out.yaml";
        place_file_ = temp_dir_ / "place.yaml";
        restore_file_ = temp_dir_ / "restore.yaml";
        writeFile(move_file_, validTrajectoryYaml(10.0));
        writeFile(take_out_file_, validTrajectoryYaml(20.0));
        writeFile(place_file_, validTrajectoryYaml(30.0));
        writeFile(restore_file_, validTrajectoryYaml(40.0));
    }

    void TearDown() override
    {
        StopSystem();
        if (!temp_dir_.empty()) {
            std::error_code ec;
            std::filesystem::remove_all(temp_dir_, ec);
        }
    }

    void StartSystem(const std::vector<rclcpp::Parameter> & extra_parameters = {})
    {
        helper_node_ = std::make_shared<rclcpp::Node>("rm26_energy_unit_pap_test_helper");

        trajectory_subscription_ = helper_node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
            trajectory_topic_,
            rclcpp::QoS(10),
            [this](trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(events_mutex_);
                std::vector<double> positions;
                if (!msg->points.empty()) {
                    positions = msg->points.back().positions;
                }
                events_.push_back({"trajectory", msg->joint_names, positions, msg->points.size()});
            });

        open_subscription_ = helper_node_->create_subscription<std_msgs::msg::Bool>(
            open_gripper_topic_,
            rclcpp::QoS(10),
            [this](std_msgs::msg::Bool::SharedPtr msg) {
                if (!msg->data) {
                    return;
                }
                std::lock_guard<std::mutex> lock(events_mutex_);
                events_.push_back({"open", {}, {}, 0U});
            });

        close_subscription_ = helper_node_->create_subscription<std_msgs::msg::Bool>(
            close_gripper_topic_,
            rclcpp::QoS(10),
            [this](std_msgs::msg::Bool::SharedPtr msg) {
                if (!msg->data) {
                    return;
                }
                std::lock_guard<std::mutex> lock(events_mutex_);
                events_.push_back({"close", {}, {}, 0U});
            });

        joint_state_publisher_ = helper_node_->create_publisher<sensor_msgs::msg::JointState>(
            joint_state_topic_,
            rclcpp::SensorDataQoS());

        interrupt_publisher_ = helper_node_->create_publisher<std_msgs::msg::Bool>(
            interrupt_topic_,
            rclcpp::QoS(10));

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides(BuildParameters(extra_parameters));
        dut_node_ = std::make_shared<Rm26EnergyUnitPap>(options);

        store_client_ = helper_node_->create_client<Trigger>("dut/store_energy_unit");
        take_client_ = helper_node_->create_client<Trigger>("dut/take_energy_unit");

        executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
            rclcpp::ExecutorOptions(),
            2U);
        executor_->add_node(helper_node_);
        executor_->add_node(dut_node_);
        executor_thread_ = std::thread([this]() {executor_->spin();});

        ASSERT_TRUE(store_client_->wait_for_service(1s));
        ASSERT_TRUE(take_client_->wait_for_service(1s));
        ASSERT_TRUE(waitFor(
            [this]() {
                return dut_node_->count_subscribers(trajectory_topic_) > 0 &&
                       dut_node_->count_subscribers(open_gripper_topic_) > 0 &&
                       dut_node_->count_subscribers(close_gripper_topic_) > 0 &&
                       joint_state_publisher_->get_subscription_count() > 0 &&
                       interrupt_publisher_->get_subscription_count() > 0;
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

        store_client_.reset();
        take_client_.reset();
        trajectory_subscription_.reset();
        open_subscription_.reset();
        close_subscription_.reset();
        joint_state_publisher_.reset();
        interrupt_publisher_.reset();
        dut_node_.reset();
        helper_node_.reset();
        executor_.reset();
    }

    std::vector<rclcpp::Parameter> BuildParameters(
        const std::vector<rclcpp::Parameter> & extra_parameters) const
    {
        std::vector<rclcpp::Parameter> parameters{
            rclcpp::Parameter("store_pipeline_service_name", "dut/store_energy_unit"),
            rclcpp::Parameter("take_pipeline_service_name", "dut/take_energy_unit"),
            rclcpp::Parameter("trajectory_topic", trajectory_topic_),
            rclcpp::Parameter("joint_state_topic", joint_state_topic_),
            rclcpp::Parameter("move_to_energy_unit_trajectory_file", move_file_.string()),
            rclcpp::Parameter("take_out_energy_unit_trajectory_file", take_out_file_.string()),
            rclcpp::Parameter("place_energy_unit_trajectory_file", place_file_.string()),
            rclcpp::Parameter("restore_trajectory_file", restore_file_.string()),
            rclcpp::Parameter("trajectory_completion_extra_wait_sec", 0.001),
            rclcpp::Parameter("enable_trajectory_interpolation", true),
            rclcpp::Parameter("trajectory_interpolation_time_interval_sec", 0.01),
            rclcpp::Parameter("trajectory_interpolation_max_joint_step_rad", 0.1),
            rclcpp::Parameter("trajectory_interpolation_joint_state_timeout_sec", 0.001),
            rclcpp::Parameter("open_gripper_topic", open_gripper_topic_),
            rclcpp::Parameter("close_gripper_topic", close_gripper_topic_),
            rclcpp::Parameter("interrupt_topic", interrupt_topic_),
            rclcpp::Parameter("wait_after_open_gripper_sec", 0.001),
            rclcpp::Parameter("wait_after_close_gripper_sec", 0.001),
            rclcpp::Parameter("gripper_command_wait_for_subscription_timeout_sec", 0.001),
        };
        parameters.insert(parameters.end(), extra_parameters.begin(), extra_parameters.end());
        return parameters;
    }

    std::shared_ptr<Trigger::Response> callTrigger(
        const rclcpp::Client<Trigger>::SharedPtr & client)
    {
        auto future = client->async_send_request(std::make_shared<Trigger::Request>());
        const auto status = future.wait_for(2s);
        EXPECT_EQ(status, std::future_status::ready);
        if (status != std::future_status::ready) {
            return {};
        }
        return future.get();
    }

    void publishInterrupt()
    {
        std_msgs::msg::Bool message;
        message.data = true;
        interrupt_publisher_->publish(message);
    }

    void publishJointState(
        const std::vector<std::string> & joint_names,
        const std::vector<double> & positions)
    {
        sensor_msgs::msg::JointState message;
        message.header.stamp = helper_node_->now();
        message.name = joint_names;
        message.position = positions;

        for (int i = 0; i < 3; ++i) {
            joint_state_publisher_->publish(message);
        }
        std::this_thread::sleep_for(50ms);
    }

    std::vector<Event> events() const
    {
        std::lock_guard<std::mutex> lock(events_mutex_);
        return events_;
    }

    static bool sameEvent(const Event & lhs, const Event & rhs)
    {
        return lhs.type == rhs.type &&
               lhs.joint_names == rhs.joint_names &&
               lhs.positions == rhs.positions &&
               lhs.points_size == rhs.points_size;
    }

    std::vector<Event> compactEvents() const
    {
        std::vector<Event> compacted;
        for (const auto & event : events()) {
            if (!compacted.empty() && sameEvent(compacted.back(), event)) {
                continue;
            }
            compacted.push_back(event);
        }
        return compacted;
    }

    std::filesystem::path temp_dir_;
    std::filesystem::path move_file_;
    std::filesystem::path take_out_file_;
    std::filesystem::path place_file_;
    std::filesystem::path restore_file_;

    const std::string trajectory_topic_{"/rm26_energy_unit_pap_test/trajectory"};
    const std::string open_gripper_topic_{"/rm26_energy_unit_pap_test/open"};
    const std::string close_gripper_topic_{"/rm26_energy_unit_pap_test/close"};
    const std::string interrupt_topic_{"/rm26_energy_unit_pap_test/interrupt"};
    const std::string joint_state_topic_{"/rm26_energy_unit_pap_test/joint_states"};

    std::shared_ptr<rclcpp::Node> helper_node_;
    std::shared_ptr<Rm26EnergyUnitPap> dut_node_;
    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread executor_thread_;

    rclcpp::Client<Trigger>::SharedPtr store_client_;
    rclcpp::Client<Trigger>::SharedPtr take_client_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_subscription_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr open_subscription_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr close_subscription_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr interrupt_publisher_;

    mutable std::mutex events_mutex_;
    std::vector<Event> events_;
};

TEST_F(Rm26EnergyUnitPapTest, LoadsValidTrajectoryAndDuration)
{
    const auto path = temp_dir_ / "valid.yaml";
    writeFile(path, validTrajectoryYaml(1.0, 0.25));

    const auto loaded = loadTrajectoryFromYamlFile(path);

    EXPECT_EQ(loaded.trajectory.joint_names, std::vector<std::string>({"j0", "j1"}));
    EXPECT_EQ(loaded.trajectory.points.size(), 2U);
    EXPECT_DOUBLE_EQ(loaded.duration_sec, 0.25);
}

TEST_F(Rm26EnergyUnitPapTest, RejectsInvalidTrajectoryFiles)
{
    const auto relative_path = std::filesystem::path("relative.yaml");
    EXPECT_THROW(loadTrajectoryFromYamlFile(relative_path), std::runtime_error);

    const auto empty_joints = temp_dir_ / "empty_joints.yaml";
    writeFile(empty_joints, "joint_names: []\npoints: []\n");
    EXPECT_THROW(loadTrajectoryFromYamlFile(empty_joints), std::runtime_error);

    const auto negative_time = temp_dir_ / "negative_time.yaml";
    writeFile(
        negative_time,
        "joint_names: [j0]\npoints:\n  - time_from_start: -0.1\n    positions: [0.0]\n");
    EXPECT_THROW(loadTrajectoryFromYamlFile(negative_time), std::runtime_error);

    const auto non_monotonic = temp_dir_ / "non_monotonic.yaml";
    writeFile(
        non_monotonic,
        "joint_names: [j0]\npoints:\n"
        "  - time_from_start: 0.2\n    positions: [0.0]\n"
        "  - time_from_start: 0.1\n    positions: [0.0]\n");
    EXPECT_THROW(loadTrajectoryFromYamlFile(non_monotonic), std::runtime_error);

    const auto bad_positions = temp_dir_ / "bad_positions.yaml";
    writeFile(
        bad_positions,
        "joint_names: [j0, j1]\npoints:\n"
        "  - time_from_start: 0.0\n    positions: [0.0]\n");
    EXPECT_THROW(loadTrajectoryFromYamlFile(bad_positions), std::runtime_error);

    const auto bad_velocities = temp_dir_ / "bad_velocities.yaml";
    writeFile(
        bad_velocities,
        "joint_names: [j0, j1]\npoints:\n"
        "  - time_from_start: 0.0\n"
        "    positions: [0.0, 0.0]\n"
        "    velocities: [0.0]\n");
    EXPECT_THROW(loadTrajectoryFromYamlFile(bad_velocities), std::runtime_error);
}

TEST_F(Rm26EnergyUnitPapTest, StorePublishesPlaceOpenRestore)
{
    StartSystem();

    const auto response = callTrigger(store_client_);

    ASSERT_TRUE(response);
    EXPECT_TRUE(response->success) << response->message;
    ASSERT_TRUE(waitFor([this]() {return compactEvents().size() >= 3U;}, 1s));

    const auto captured_events = compactEvents();
    ASSERT_GE(captured_events.size(), 3U);
    EXPECT_EQ(captured_events[0].type, "trajectory");
    ASSERT_FALSE(captured_events[0].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[0].positions[0], 30.0);
    EXPECT_EQ(captured_events[1].type, "open");
    EXPECT_EQ(captured_events[2].type, "trajectory");
    ASSERT_FALSE(captured_events[2].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[2].positions[0], 40.0);
}

TEST_F(Rm26EnergyUnitPapTest, TakePublishesOpenMoveCloseTakeOut)
{
    StartSystem();

    const auto response = callTrigger(take_client_);

    ASSERT_TRUE(response);
    EXPECT_TRUE(response->success) << response->message;
    ASSERT_TRUE(waitFor([this]() {return compactEvents().size() >= 4U;}, 1s));

    const auto captured_events = compactEvents();
    ASSERT_GE(captured_events.size(), 4U);
    EXPECT_EQ(captured_events[0].type, "open");
    EXPECT_EQ(captured_events[1].type, "trajectory");
    ASSERT_FALSE(captured_events[1].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[1].positions[0], 10.0);
    EXPECT_EQ(captured_events[2].type, "close");
    EXPECT_EQ(captured_events[3].type, "trajectory");
    ASSERT_FALSE(captured_events[3].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[3].positions[0], 20.0);
}

TEST_F(Rm26EnergyUnitPapTest, StorePublishesInterpolationBeforePlaceWhenJointStateAvailable)
{
    StartSystem({
        rclcpp::Parameter("trajectory_interpolation_joint_state_timeout_sec", 1.0),
    });
    publishJointState({"j1", "j0"}, {0.2, 0.3});

    const auto response = callTrigger(store_client_);

    ASSERT_TRUE(response);
    EXPECT_TRUE(response->success) << response->message;
    ASSERT_TRUE(waitFor([this]() {return compactEvents().size() >= 4U;}, 1s));

    const auto captured_events = compactEvents();
    ASSERT_GE(captured_events.size(), 4U);
    EXPECT_EQ(captured_events[0].type, "trajectory");
    EXPECT_EQ(captured_events[0].points_size, 4U);
    ASSERT_FALSE(captured_events[0].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[0].positions[0], 0.0);
    EXPECT_DOUBLE_EQ(captured_events[0].positions[1], 0.0);

    EXPECT_EQ(captured_events[1].type, "trajectory");
    ASSERT_FALSE(captured_events[1].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[1].positions[0], 30.0);
    EXPECT_EQ(captured_events[2].type, "open");
    EXPECT_EQ(captured_events[3].type, "trajectory");
    ASSERT_FALSE(captured_events[3].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[3].positions[0], 40.0);
}

TEST_F(Rm26EnergyUnitPapTest, TakePublishesInterpolationBeforeMoveWhenJointStateAvailable)
{
    StartSystem({
        rclcpp::Parameter("trajectory_interpolation_joint_state_timeout_sec", 1.0),
    });
    publishJointState({"j1", "j0"}, {0.2, 0.3});

    const auto response = callTrigger(take_client_);

    ASSERT_TRUE(response);
    EXPECT_TRUE(response->success) << response->message;
    ASSERT_TRUE(waitFor([this]() {return compactEvents().size() >= 5U;}, 1s));

    const auto captured_events = compactEvents();
    ASSERT_GE(captured_events.size(), 5U);
    EXPECT_EQ(captured_events[0].type, "open");
    EXPECT_EQ(captured_events[1].type, "trajectory");
    EXPECT_EQ(captured_events[1].points_size, 4U);
    ASSERT_FALSE(captured_events[1].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[1].positions[0], 0.0);
    EXPECT_DOUBLE_EQ(captured_events[1].positions[1], 0.0);

    EXPECT_EQ(captured_events[2].type, "trajectory");
    ASSERT_FALSE(captured_events[2].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[2].positions[0], 10.0);
    EXPECT_EQ(captured_events[3].type, "close");
    EXPECT_EQ(captured_events[4].type, "trajectory");
    ASSERT_FALSE(captured_events[4].positions.empty());
    EXPECT_DOUBLE_EQ(captured_events[4].positions[0], 20.0);
}

TEST_F(Rm26EnergyUnitPapTest, ConcurrentPipelinesReturnBusyForOneRequest)
{
    StartSystem({
        rclcpp::Parameter("trajectory_completion_extra_wait_sec", 1.0),
    });

    auto first_future = store_client_->async_send_request(std::make_shared<Trigger::Request>());
    ASSERT_TRUE(waitFor(
        [this]() {
            return !events().empty();
        },
        1s));

    auto second_future = take_client_->async_send_request(std::make_shared<Trigger::Request>());

    ASSERT_EQ(second_future.wait_for(2s), std::future_status::ready);
    ASSERT_EQ(first_future.wait_for(5s), std::future_status::ready);

    const auto first_response = first_future.get();
    const auto second_response = second_future.get();
    ASSERT_TRUE(first_response);
    ASSERT_TRUE(second_response);

    const int success_count =
        (first_response->success ? 1 : 0) + (second_response->success ? 1 : 0);
    EXPECT_EQ(success_count, 1);

    const auto busy_message =
        first_response->success ? second_response->message : first_response->message;
    EXPECT_NE(busy_message.find("Another pipeline is already running"), std::string::npos);
}

TEST_F(Rm26EnergyUnitPapTest, InterruptStopsRunningPipeline)
{
    StartSystem({
        rclcpp::Parameter("trajectory_completion_extra_wait_sec", 2.0),
    });

    auto future = store_client_->async_send_request(std::make_shared<Trigger::Request>());
    ASSERT_TRUE(waitFor([this]() {return events().size() >= 1U;}, 1s));

    publishInterrupt();

    ASSERT_EQ(future.wait_for(2s), std::future_status::ready);
    const auto response = future.get();
    ASSERT_TRUE(response);
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("interrupted"), std::string::npos);

    std::this_thread::sleep_for(100ms);
    const auto captured_events = compactEvents();
    ASSERT_GE(captured_events.size(), 1U);
    EXPECT_EQ(captured_events[0].type, "trajectory");
    EXPECT_EQ(captured_events.size(), 1U);
}

TEST_F(Rm26EnergyUnitPapTest, IdleInterruptDoesNotAffectNextPipeline)
{
    StartSystem();

    publishInterrupt();
    std::this_thread::sleep_for(100ms);

    const auto response = callTrigger(store_client_);

    ASSERT_TRUE(response);
    EXPECT_TRUE(response->success) << response->message;
    ASSERT_TRUE(waitFor([this]() {return events().size() >= 3U;}, 1s));
}

TEST_F(Rm26EnergyUnitPapTest, NodeRejectsMissingTrajectoryAtStartup)
{
    const auto missing_path = temp_dir_ / "missing.yaml";

    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides(BuildParameters({
        rclcpp::Parameter("restore_trajectory_file", missing_path.string()),
    }));

    EXPECT_THROW(std::make_shared<Rm26EnergyUnitPap>(options), std::runtime_error);
}

}  // namespace
}  // namespace rm26_energy_unit_pap
