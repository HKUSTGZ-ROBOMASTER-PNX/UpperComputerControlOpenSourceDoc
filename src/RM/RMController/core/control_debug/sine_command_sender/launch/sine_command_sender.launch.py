from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory("sine_command_sender"), "config")
    config_file = os.path.join(config_dir, "sine_command_sender.yaml")

    return LaunchDescription(
        [
            Node(
                package="sine_command_sender",
                executable="sine_command_sender_node",
                name="sine_command_sender",
                parameters=[config_file],
                output="screen",
            ),
        ]
    )
