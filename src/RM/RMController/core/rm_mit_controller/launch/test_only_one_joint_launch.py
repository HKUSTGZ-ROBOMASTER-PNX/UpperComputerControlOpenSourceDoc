from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch_ros.actions import Node
from launch import LaunchDescription
import yaml
import os
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, Command

def generate_launch_description():
    robot_description_pkg_dir = get_package_share_directory('rm_mit_controller')
    xacro_file = os.path.join(robot_description_pkg_dir, 'config', 'test_only_one_joint', 'robot.urdf.xacro')
    robot_description_content = Command(['xacro', ' ', xacro_file])

    controller_config_pkg_dir = get_package_share_directory('rm_mit_controller')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'config', 'test_only_one_joint', 'ros2_controller.yaml')
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content}],
        output='screen'
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            controller_config_file
            ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output='screen'
    )

    spawner = Node(
        package='controller_manager',
        executable='spawner',
        name="spawner",
        arguments=[
            "joint_state_broadcaster",
            "rm_mit_controller",
            '--param-file',
            controller_config_file
            ],
    )

    params_file = os.path.join(get_package_share_directory('rm_mit_controller'), 'config', 'test_only_one_joint', 'remote_adapter.yaml')

    remote_adapter_node = Node(
        package='remote_adapter',
        executable='remote_adapter_node',
        name='remote_adapter',
        output='screen',
        parameters=[params_file]
    )

    rm_manager = Node(
        package="rm_manager",
        executable="rm_manager",
        parameters=[
            # {"referee_port": "None"}
        ]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        output='screen',
        parameters=[{'robot_description': robot_description_content}]
    )

    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager_node,
        spawner,
        remote_adapter_node,
        rm_manager,
        # rviz,
    ])