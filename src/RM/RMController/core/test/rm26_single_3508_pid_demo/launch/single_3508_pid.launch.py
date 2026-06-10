from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('rm26_single_3508_pid_demo')
    xacro_file = PathJoinSubstitution([pkg_share, 'config', 'single_3508.urdf.xacro'])
    default_controller_config = PathJoinSubstitution(
        [pkg_share, 'config', 'single_3508_pid_controller.yaml']
    )

    can_port = LaunchConfiguration('can_port')
    motor_can_id = LaunchConfiguration('motor_can_id')
    controller_config = LaunchConfiguration('controller_config')

    robot_description_content = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_file,
        ' ',
        'can_port:=',
        can_port,
        ' ',
        'motor_can_id:=',
        motor_can_id,
    ])

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content}],
        output='screen',
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controller_config],
        remappings=[('~/robot_description', '/robot_description')],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    pid_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'single_3508_pid_controller',
            '--controller-manager',
            '/controller_manager',
            '--param-file',
            controller_config,
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'can_port',
            default_value='can0',
            description='SocketCAN interface used by the DJI M3508 motor.',
        ),
        DeclareLaunchArgument(
            'motor_can_id',
            default_value='1',
            description='DJI motor CAN ID configured on the C620 ESC.',
        ),
        DeclareLaunchArgument(
            'controller_config',
            default_value=default_controller_config,
            description='Controller YAML file for the single motor PID demo.',
        ),
        robot_state_publisher_node,
        controller_manager_node,
        joint_state_broadcaster_spawner,
        pid_controller_spawner,
    ])
