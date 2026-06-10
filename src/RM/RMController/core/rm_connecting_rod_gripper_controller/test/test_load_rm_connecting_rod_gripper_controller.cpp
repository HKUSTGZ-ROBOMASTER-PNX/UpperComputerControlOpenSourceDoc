#include <memory>
#include <cstdlib>
#include <string>

#include "gtest/gtest.h"

#include "controller_interface/controller_interface_base.hpp"
#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

const char * kTestRobotUrdf =
    R"(
<robot name="test_robot">
    <link name="base_link"/>
    <link name="finger_link"/>
    <joint name="motor" type="revolute">
        <parent link="base_link"/>
        <child link="finger_link"/>
        <origin xyz="0 0 0" rpy="0 0 0"/>
        <axis xyz="0 0 1"/>
        <limit lower="-3.14" upper="3.14" effort="10" velocity="10"/>
    </joint>
    <ros2_control name="test_robot_control" type="system">
        <hardware>
            <plugin>mock_components/GenericSystem</plugin>
        </hardware>
        <joint name="motor">
            <command_interface name="effort"/>
            <state_interface name="position">
                <param name="initial_value">-1.0</param>
            </state_interface>
            <state_interface name="velocity"/>
            <state_interface name="effort"/>
        </joint>
    </ros2_control>
</robot>)";

class ControllerLoadTest : public ::testing::Test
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

}  // namespace

TEST_F(ControllerLoadTest, loadConfigureActivateAndUpdateController)
{
    const char * existing_ament_prefix = std::getenv("AMENT_PREFIX_PATH");
    std::string ament_prefix_path = existing_ament_prefix ? std::string(existing_ament_prefix) : "";
    if (ament_prefix_path.find(TEST_INSTALL_PREFIX) == std::string::npos) {
        ament_prefix_path =
            std::string(TEST_INSTALL_PREFIX) +
            (ament_prefix_path.empty() ? "" : ":" + ament_prefix_path);
    }
    ASSERT_EQ(setenv("AMENT_PREFIX_PATH", ament_prefix_path.c_str(), 1), 0);

    const char * existing_ld_library_path = std::getenv("LD_LIBRARY_PATH");
    const std::string test_lib_path = std::string(TEST_INSTALL_PREFIX) + "/lib";
    std::string ld_library_path = existing_ld_library_path ? std::string(existing_ld_library_path) : "";
    if (ld_library_path.find(test_lib_path) == std::string::npos) {
        ld_library_path = test_lib_path + (ld_library_path.empty() ? "" : ":" + ld_library_path);
    }
    ASSERT_EQ(setenv("LD_LIBRARY_PATH", ld_library_path.c_str(), 1), 0);

    {
        auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        auto cm = std::make_unique<controller_manager::ControllerManager>(
            executor,
            kTestRobotUrdf,
            true,
            "test_controller_manager");

        const std::string test_file_path =
            std::string(TEST_FILES_DIRECTORY) + "/test_rm_connecting_rod_gripper_controller_params.yaml";

        cm->set_parameter({"test_gripper.params_file", test_file_path});
        cm->set_parameter(
            {"test_gripper.type", "RM_hardware_interface/RMConnectingRodGripperController"});

        auto controller = cm->load_controller(
            "test_gripper",
            "RM_hardware_interface/RMConnectingRodGripperController");
        ASSERT_NE(controller, nullptr);

        EXPECT_EQ(
            cm->configure_controller("test_gripper"),
            controller_interface::return_type::OK);

        EXPECT_EQ(
            cm->switch_controller(
                {"test_gripper"},
                {},
                controller_manager_msgs::srv::SwitchController::Request::STRICT),
            controller_interface::return_type::OK);

        executor->cancel();
        cm.reset();
        executor.reset();
    }
}
