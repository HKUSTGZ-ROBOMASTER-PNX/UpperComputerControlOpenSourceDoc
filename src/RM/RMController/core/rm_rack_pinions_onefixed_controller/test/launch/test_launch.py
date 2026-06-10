import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('rm_rack_pinions_onefixed_controller')
    xacro_file = os.path.join(pkg_dir, 'test', 'config', 'robot.urdf.xacro')
    controller_config = os.path.join(pkg_dir, 'test', 'config', 'ros2_controller.yaml')

    robot_description = Command(['xacro', ' ', xacro_file])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controller_config],
        remappings=[('~/robot_description', '/robot_description')],
        output='screen',
    )

    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['rack_controller', '--param-file', controller_config],
        output='screen',
    )

    return LaunchDescription([
        robot_state_publisher,
        controller_manager,
        spawner,
    ])
