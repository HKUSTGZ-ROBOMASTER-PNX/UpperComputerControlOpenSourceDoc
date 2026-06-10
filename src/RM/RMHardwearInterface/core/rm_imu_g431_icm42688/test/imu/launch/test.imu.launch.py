import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node


def generate_launch_description():
    package_share_dir = get_package_share_directory("rm_imu_g431_icm42688")
    xacro_file = os.path.join(package_share_dir, "test", "imu", "config", "test_robot.urdf.xacro")
    controller_config_file = os.path.join(
        package_share_dir,
        "test",
        "imu",
        "config",
        "ros2_controller.yaml",
    )

    robot_description_content = Command(["xacro", " ", xacro_file])

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description_content}],
        output="screen",
    )

    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[controller_config_file],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="screen",
    )

    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager_node,
    ])
