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
    robot_description_pkg_dir = get_package_share_directory('test_rm26_version1_engineering_model')
    xacro_file = os.path.join(robot_description_pkg_dir, 'config', 'rm26_version1_engineering_model.xacro')
    robot_description_content = Command(['xacro', ' ', xacro_file, ' ', 'use_mock_hardware:=false'])

    controller_config_pkg_dir = get_package_share_directory('test_rm26_version1_engineering_model')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'config', 'ros2_controllers.yaml')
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
                controller_config_file,
                {"cpu_affinity" : 1},
                {"thread_priority" : 99}
            ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output='screen'
    )

    arm_controllers = Node(
        package='controller_manager',
        executable='spawner',
        name="spawner",
        arguments=[
            "end_differential_controller",
            "rm_mit_controller",
            "arm_control_group_controller",
            "joint_state_broadcaster",
            '--param-file',
            controller_config_file
            ],
    )

    chasis_controllers = Node(
        package='controller_manager',
        executable='spawner',
        name="spawner",
        arguments=[
            "chasis_power_controller",
            "chasis_pid_controller",
            "mcknum_controller",
            '--param-file',
            controller_config_file
            ],
    )

    remote_controller_node = Node(
        package="remote_controller",
        executable="remote_controller",
        parameters=[
            {"max_x" : 2.0},
            {"max_y" : 2.0},
            {"max_z" : 6.0},
        ]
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
        arm_controllers,
        chasis_controllers,
        remote_controller_node,
        rm_manager,
        rviz,
    ])