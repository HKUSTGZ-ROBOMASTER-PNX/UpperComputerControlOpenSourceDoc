from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch_ros.actions import Node
from launch import LaunchDescription
import yaml
import os
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription

def custom_control_launch(ld : LaunchDescription):
    config_path = os.path.join(
        get_package_share_directory('rm_custom_controller'),
        'test',
        'rm26_version2_double_test',
        'params.yaml'
    )

    ld.add_action(Node(
        package='rm_custom_controller',
        executable='rm_custom_controller_node',
        name='rm_right_custom_controller',
        output='screen',
        parameters=[config_path],
        # arguments=['--ros-args', '--log-level', 'debug'],
    ))

    ld.add_action(Node(
        package='rm_custom_controller',
        executable='rm_custom_controller_node',
        name='rm_left_custom_controller',
        output='screen',
        parameters=[config_path],
        # arguments=['--ros-args', '--log-level', 'debug'],
    ))


def generate_launch_description():
    """Simple launch to visualize the robot URDF in RViz.

    Provides launch arguments:
    - urdf_path: path to the URDF file to load (defaults to package URDF)
    - use_gui: whether to run joint_state_publisher_gui (true/false)
    - rviz_config: optional rviz config file path
    """
    ld = LaunchDescription()

    custom_control_launch(ld)

    return ld