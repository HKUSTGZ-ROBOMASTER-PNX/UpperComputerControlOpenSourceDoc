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
    robot_description_pkg_dir = get_package_share_directory('rm26_custom_controller_test')
    xacro_file = os.path.join(robot_description_pkg_dir, 'config', 'rm26_custom_controller_v2.urdf.xacro')
    robot_description_content = Command(['xacro', ' ', xacro_file, ' ', 'use_mock_hardware:=false'])
    namespace = "custom_controller"

    controller_config_pkg_dir = get_package_share_directory('rm26_custom_controller_test')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'config', 'ros2_controllers.yaml')
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content}],
        namespace=namespace,
        output='screen'
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
                controller_config_file,
            ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        namespace=namespace,
        output='screen'
    )


    ros2_controllers = Node(
        package='controller_manager',
        executable='spawner',
        name="spawner",
        arguments=[
            # joint state broadcaster
            "joint_state_broadcaster",

            '--param-file',
            controller_config_file
            ],
        namespace=namespace,
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        output='screen',
        parameters=[{'robot_description': robot_description_content}],
        arguments=['-d', os.path.join(robot_description_pkg_dir, 'config', 'rviz.rviz')],
    )

    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager_node,
        ros2_controllers,

        rviz,
    ])