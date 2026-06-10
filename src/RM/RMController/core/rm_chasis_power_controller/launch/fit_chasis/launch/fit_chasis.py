import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, Command

def generate_launch_description():
    robot_description_pkg_dir = get_package_share_directory('rm_chasis_power_controller')
    urdf_file = os.path.join(robot_description_pkg_dir, "launch", "fit_chasis", 'config', 'test_robot.urdf.xacro')
    
    robot_description_content = Command(['xacro', ' ', urdf_file])

    controller_config_pkg_dir = get_package_share_directory('rm_chasis_power_controller')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'launch', "fit_chasis", 'config', 'ros2_controller.yaml')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content}],
        output='screen'
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controller_config_file],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output='screen'
    )

    # 启动控制器
    spawner_external = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            "param_fit_controller_sine",
            "velocity_controller",
            '--param-file',
            controller_config_file
            ],
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager_node,
        spawner_external,
    ])
