#include <array>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <sys/wait.h>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "gtest/gtest.h"
#include "rclcpp/parameter.hpp"
#include "rclcpp/rclcpp.hpp"

#define private public
#include "rm_custom_ik_controller/rm_custom_ik_controller.hpp"
#undef private

namespace
{

struct CommandResult
{
    std::string output;
    int exit_code{-1};
    bool exited_normally{false};
    bool terminated_by_signal{false};
    int term_signal{0};
};

std::string read_file(const std::string & file_path)
{
    std::ifstream ifs(file_path);
    if (!ifs.is_open()) {
        throw std::runtime_error("failed to open file: " + file_path);
    }

    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

CommandResult run_command_capture_stdout(const std::string & command)
{
    std::array<char, 4096> buffer{};
    CommandResult result;

    FILE * pipe = popen(command.c_str(), "r");
    if (!pipe) {
        return result;
    }

    while (fgets(buffer.data(), static_cast<int>(buffer.size()), pipe) != nullptr) {
        result.output.append(buffer.data());
    }

    const int rc = pclose(pipe);
    if (rc == -1) {
        return result;
    }

    if (WIFEXITED(rc)) {
        result.exited_normally = true;
        result.exit_code = WEXITSTATUS(rc);
        return result;
    }

    if (WIFSIGNALED(rc)) {
        result.terminated_by_signal = true;
        result.term_signal = WTERMSIG(rc);
        result.exit_code = 128 + result.term_signal;
    }

    return result;
}

void declare_or_set_string_param(
    const std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> & node,
    const std::string & key,
    const std::string & value)
{
    if (node->has_parameter(key)) {
        (void)node->set_parameter(rclcpp::Parameter(key, value));
    } else {
        (void)node->declare_parameter<std::string>(key, value);
    }
}

void declare_or_set_double_param(
    const std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> & node,
    const std::string & key,
    double value)
{
    if (node->has_parameter(key)) {
        (void)node->set_parameter(rclcpp::Parameter(key, value));
    } else {
        (void)node->declare_parameter<double>(key, value);
    }
}

void inject_moveit_model_params(
    const std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> & node)
{
    const auto pkg_share =
        ament_index_cpp::get_package_share_directory("rm26_version2_engineering_model_moveit");
    const auto urdf_xacro_file =
        pkg_share + "/config/rm26_version2_engineering_model.urdf.xacro";
    const auto srdf_file =
        pkg_share + "/config/rm26_version2_engineering_model.srdf";

    const std::string xacro_command =
        "xacro '" + urdf_xacro_file + "' use_mock_hardware:=true";
    const CommandResult xacro_result = run_command_capture_stdout(xacro_command);
    if (!xacro_result.exited_normally || xacro_result.exit_code != 0 || xacro_result.output.empty()) {
        std::ostringstream oss;
        oss << "xacro command failed: " << xacro_command
            << ", exited_normally=" << (xacro_result.exited_normally ? "true" : "false")
            << ", exit_code=" << xacro_result.exit_code;
        if (xacro_result.terminated_by_signal) {
            oss << ", signal=" << xacro_result.term_signal;
        }
        throw std::runtime_error(oss.str());
    }

    const std::string & robot_description = xacro_result.output;
    const std::string robot_description_semantic = read_file(srdf_file);
    if (robot_description_semantic.empty()) {
        throw std::runtime_error("empty SRDF content: " + srdf_file);
    }

    declare_or_set_string_param(node, "robot_description", robot_description);
    declare_or_set_string_param(node, "robot_description_semantic", robot_description_semantic);
    declare_or_set_string_param(
        node,
        "robot_description_kinematics.right_arm_group.kinematics_solver",
        "cached_ik_kinematics_plugin/CachedKDLKinematicsPlugin");
    declare_or_set_double_param(
        node,
        "robot_description_kinematics.right_arm_group.kinematics_solver_search_resolution",
        0.005);
    declare_or_set_double_param(
        node,
        "robot_description_kinematics.right_arm_group.kinematics_solver_timeout",
        0.005);
}

std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> make_controller(
    const std::string & tip_link)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("base_frame", "base_link"),
        rclcpp::Parameter("target_frame", "right_ee_target"),
        rclcpp::Parameter("move_group_name", "right_arm_group"),
        rclcpp::Parameter("tip_link", tip_link),
        rclcpp::Parameter("auto_start", false),
    });

    auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
    inject_moveit_model_params(node);
    return node;
}

bool find_fixed_chain_mappable_tip(
    const std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> & node,
    std::string & tip_outside_group,
    std::string & expected_ik_tip)
{
    tip_outside_group.clear();
    expected_ik_tip.clear();
    if (!node || !node->robot_model_ || !node->joint_model_group_) {
        return false;
    }

    for (const auto & link_name : node->robot_model_->getLinkModelNames()) {
        if (node->joint_model_group_->hasLinkModel(link_name)) {
            continue;
        }

        const moveit::core::LinkModel * current = node->robot_model_->getLinkModel(link_name);
        if (!current) {
            continue;
        }

        bool fixed_chain = true;
        while (current && !node->joint_model_group_->hasLinkModel(current->getName())) {
            const moveit::core::JointModel * parent_joint = current->getParentJointModel();
            const moveit::core::LinkModel * parent_link = current->getParentLinkModel();
            if (!parent_joint || !parent_link) {
                fixed_chain = false;
                break;
            }
            if (parent_joint->getType() != moveit::core::JointModel::FIXED) {
                fixed_chain = false;
                break;
            }
            current = parent_link;
        }

        if (!fixed_chain || !current) {
            continue;
        }

        if (!node->joint_model_group_->canSetStateFromIK(current->getName())) {
            continue;
        }

        tip_outside_group = link_name;
        expected_ik_tip = current->getName();
        return true;
    }

    return false;
}

class InitMoveitIntegrationTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok()) {
            rclcpp::init(0, nullptr);
        }
    }

    static void TearDownTestSuite()
    {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }
};

TEST_F(InitMoveitIntegrationTest, accepts_ik_supported_tip_with_real_model)
{
    std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> node;
    try {
        node = make_controller("right_j5_link");
    } catch (const ament_index_cpp::PackageNotFoundError & e) {
        GTEST_SKIP() << "Skip integration test: " << e.what();
    }
    ASSERT_NE(node, nullptr);

    ASSERT_TRUE(node->init_moveit());
    EXPECT_TRUE(node->moveit_initialized_);
    EXPECT_EQ(node->tip_link_, "right_j5_link");
    EXPECT_EQ(node->ik_tip_link_, "right_j5_link");
    EXPECT_TRUE(node->joint_model_group_->hasLinkModel("right_j5_link"));
}

TEST_F(InitMoveitIntegrationTest, rejects_invalid_target_quaternion_for_ik_target_conversion)
{
    std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> node;
    try {
        node = make_controller("right_j5_link");
    } catch (const ament_index_cpp::PackageNotFoundError & e) {
        GTEST_SKIP() << "Skip integration test: " << e.what();
    }
    ASSERT_NE(node, nullptr);
    ASSERT_TRUE(node->init_moveit());

    geometry_msgs::msg::Pose invalid_pose;
    invalid_pose.position.x = 0.3;
    invalid_pose.position.y = -0.1;
    invalid_pose.position.z = 0.4;
    invalid_pose.orientation.x = 0.0;
    invalid_pose.orientation.y = 0.0;
    invalid_pose.orientation.z = 0.0;
    invalid_pose.orientation.w = 0.0;

    geometry_msgs::msg::Pose ik_target_pose;
    EXPECT_FALSE(node->build_ik_target_pose(invalid_pose, ik_target_pose));
}

TEST_F(InitMoveitIntegrationTest, maps_fixed_chain_tip_outside_group_when_available)
{
    std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> probe_node;
    try {
        probe_node = make_controller("right_j5_link");
    } catch (const ament_index_cpp::PackageNotFoundError & e) {
        GTEST_SKIP() << "Skip integration test: " << e.what();
    }
    ASSERT_NE(probe_node, nullptr);
    ASSERT_TRUE(probe_node->init_moveit());

    std::string fixed_chain_tip;
    std::string expected_ik_tip;
    if (!find_fixed_chain_mappable_tip(probe_node, fixed_chain_tip, expected_ik_tip)) {
        GTEST_SKIP() << "No fixed-chain tip outside group available in this robot model";
    }

    std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> node;
    ASSERT_NO_THROW(node = make_controller(fixed_chain_tip));
    ASSERT_NE(node, nullptr);

    ASSERT_TRUE(node->init_moveit());
    EXPECT_EQ(node->tip_link_, fixed_chain_tip);
    EXPECT_EQ(node->ik_tip_link_, expected_ik_tip);
    EXPECT_NE(node->tip_link_, node->ik_tip_link_);
}

TEST_F(InitMoveitIntegrationTest, rejects_outside_group_tip_with_non_fixed_chain)
{
    std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> node;
    try {
        node = make_controller("right_end_link");
    } catch (const ament_index_cpp::PackageNotFoundError & e) {
        GTEST_SKIP() << "Skip integration test: " << e.what();
    }
    ASSERT_NE(node, nullptr);

    EXPECT_FALSE(node->init_moveit());
    EXPECT_FALSE(node->moveit_initialized_);
}

TEST_F(InitMoveitIntegrationTest, rejects_existing_but_ik_unsupported_tip_with_real_model)
{
    std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> probe_node;
    try {
        probe_node = make_controller("right_j5_link");
    } catch (const ament_index_cpp::PackageNotFoundError & e) {
        GTEST_SKIP() << "Skip integration test: " << e.what();
    }
    ASSERT_NE(probe_node, nullptr);
    ASSERT_TRUE(probe_node->init_moveit());

    std::string unsupported_tip;
    for (const auto & link_name : probe_node->robot_model_->getLinkModelNames()) {
        if (link_name == probe_node->tip_link_) {
            continue;
        }
        if (!probe_node->joint_model_group_->canSetStateFromIK(link_name)) {
            unsupported_tip = link_name;
            break;
        }
    }

    if (unsupported_tip.empty()) {
        GTEST_SKIP() << "No existing IK-unsupported tip found for integration failure-path test";
    }

    std::shared_ptr<rm_custom_ik_controller::RmCustomIkController> bad_node;
    ASSERT_NO_THROW(bad_node = make_controller(unsupported_tip));
    ASSERT_NE(bad_node, nullptr);

    EXPECT_FALSE(bad_node->init_moveit());
    EXPECT_FALSE(bad_node->moveit_initialized_);
}

}  // namespace
