from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch, generate_move_group_launch
from launch_ros.actions import Node
from launch import LaunchDescription
import yaml
import os
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, Command

def generate_launch_description():
    robot_description_pkg_dir = get_package_share_directory('test_2joint_model_mit_chainable')

    config_path = os.path.join(robot_description_pkg_dir, 'config')

    moveit_config = (MoveItConfigsBuilder("test_2joint_model", package_name="test_2joint_model_mit_chainable")
                     .to_moveit_configs())
    
    
    ld = generate_move_group_launch(moveit_config)

    rviz_parameters = [
        moveit_config.planning_pipelines,
        moveit_config.robot_description_kinematics,
        moveit_config.joint_limits,
    ]

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=rviz_parameters,
        arguments=['-d', os.path.join(config_path, 'moveit.rviz')]
    )

    params_file = os.path.join(config_path, 'remote_adapter.yaml')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[moveit_config.robot_description],
        output='screen'
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            os.path.join(config_path, 'ros2_controllers.yaml')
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
            "arm_controller",
            '--param-file',
            os.path.join(config_path, 'ros2_controllers.yaml')
            ],
    )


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

    ld.add_action(robot_state_publisher_node)
    ld.add_action(controller_manager_node)
    ld.add_action(spawner)
    ld.add_action(remote_adapter_node)
    ld.add_action(rm_manager)
    ld.add_action(rviz)

    return ld