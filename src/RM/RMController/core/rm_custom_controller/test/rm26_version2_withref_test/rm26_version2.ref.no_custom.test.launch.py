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

def get_custom_controller_model_launch(ld : LaunchDescription):

    namespace = 'custom_controller'

    urdf_path = os.path.join(get_package_share_directory('rm26_custom_controller_v2'), 'urdf', 'rm26_custom_controller_v2.urdf')
    rviz_config = os.path.join(get_package_share_directory('rm_custom_controller'), 'test', 'rm26_version2_withref_test', 'custom_control.rviz')

    robot_description = ''
    try:
        with open(urdf_path, 'r') as f:
            robot_description = f.read()
    except Exception as e:
        raise RuntimeError(f"Failed to read URDF file '{urdf_path}': {e}")

    ld.add_action(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace=namespace,
        output='screen',
        parameters=[{'robot_description': robot_description}]
    ))

    # rviz
    rviz_args = []
    if rviz_config:
        rviz_args = ['-d', rviz_config]
    ld.add_action(Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        namespace=namespace,
        output='screen',
        arguments=rviz_args
    ))

    return ld

def get_slave_robot_launch(ld : LaunchDescription):
    ld.add_action(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('rm26_version2_engineering_model_moveit'),
                    'launch',
                    'moveit.launch.py'
                )
            ),
    ))

def custom_control_launch(ld : LaunchDescription):
    joint_limits_path = os.path.join(
        get_package_share_directory('rm26_version2_engineering_model_moveit'),
        'config',
        'joint_limits.yaml'
    )

    config_path = os.path.join(
        get_package_share_directory('rm_custom_controller'),
        'test',
        'rm26_version2_withref_test',
        'params.yaml'
    )

    ld.add_action(Node(
        package='rm_custom_controller',
        executable='rm_custom_controller_node',
        name='rm_custom_controller',
        output='screen',
        parameters=[config_path, {'joint_limits_path': joint_limits_path}]
    ))

def rm_custom_controller_state_launch(ld : LaunchDescription):
    config_path = os.path.join(
        get_package_share_directory('rm_custom_controller'),
        'test',
        'rm26_version2_withref_test',
        'params.yaml'
    )

    ld.add_action(Node(
            package='rm_custom_controller_state',
            executable='rm_custom_controller_state',
            name='rm_custom_controller_state',
            output='screen',
            parameters=[str(config_path)]
        )
    )

def generate_launch_description():
    """Simple launch to visualize the robot URDF in RViz.

    Provides launch arguments:
    - urdf_path: path to the URDF file to load (defaults to package URDF)
    - use_gui: whether to run joint_state_publisher_gui (true/false)
    - rviz_config: optional rviz config file path
    """
    ld = LaunchDescription()

    get_custom_controller_model_launch(ld)

    get_slave_robot_launch(ld)

    rm_custom_controller_state_launch(ld)

    # custom_control_launch(ld)

    return ld