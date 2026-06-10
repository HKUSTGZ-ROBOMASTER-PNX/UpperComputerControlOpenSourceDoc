import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, Command

def generate_launch_description():
    robot_description_pkg_dir = get_package_share_directory('rm_chasis_power_controller')
    xacro_file = os.path.join(robot_description_pkg_dir, "launch", "mcknum", 'config', 'test_robot.urdf.xacro')
    robot_description_content = Command(['xacro', ' ', xacro_file])

    controller_config_pkg_dir = get_package_share_directory('rm_chasis_power_controller')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'launch', 'mcknum', 'config', 'ros2_controller.yaml')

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

    spawner = Node(
        package='controller_manager',
        executable='spawner',
        name="spawner_chasis_pid_controller",
        arguments=[
            "chasis_power_controller",
            "chasis_pid_controller",
            "mcknum_controller",
            '--param-file',
            controller_config_file
            ],
    )

    rm_manager_node = Node(
        package="rm_manager",
        executable="rm_manager",
        parameters=[
            # {"referee_port": "None"}
        ]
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

    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager_node,
        spawner,
        rm_manager_node,
        remote_controller_node
    ])

# /opt/ros/humble/lib/controller_manager/spawner mcknum_controller --param-file /home/pnx/code/RMController/install/rm_chasis_power_controller/share/rm_chasis_power_controller/test/config/mcknum/ros2_controller.yaml --activate-as-group --ros-args -r __node:=spawner