import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, Command

def generate_launch_description():
    robot_description_pkg_dir = get_package_share_directory('rm_speed_effor_controller')
    xacro_file = os.path.join(robot_description_pkg_dir, "test", 'config', "ecate", 'test_robot.urdf.xacro')
    robot_description_content = Command(['xacro', ' ', xacro_file])

    controller_config_pkg_dir = get_package_share_directory('rm_speed_effor_controller')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'test', 'config', 'ecate', 'ros2_controller.yaml')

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
            # {"cpu_affinity" : 1},
            # {"thread_priority" : 90},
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
        name="speed_controller",
        arguments=[
            "speed_controller",
            '--param-file',
            controller_config_file
            ],
    )

    params_file = os.path.join(get_package_share_directory('rm_speed_effor_controller'), 'test', 'config', 'ecate', 'remote_adapter.yaml')

    # remote_adapter_node = Node(
    #     package='remote_adapter',
    #     executable='remote_adapter_node',
    #     name='remote_adapter',
    #     output='screen',
    #     parameters=[params_file]
    # )

    # rm_manager = Node(
    #     package="rm_manager",
    #     executable="rm_manager",
    #     parameters=[
    #         # {"referee_port": "None"}
    #     ]
    # )

    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager_node,
        spawner,
        # remote_adapter_node,
        # rm_manager,
    ])