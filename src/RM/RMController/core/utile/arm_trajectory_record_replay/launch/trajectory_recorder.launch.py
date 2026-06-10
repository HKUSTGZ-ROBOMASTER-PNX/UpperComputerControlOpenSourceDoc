from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_params_file = PathJoinSubstitution(
        [FindPackageShare('arm_trajectory_record_replay'), 'config', 'recorder_example.yaml']
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Path to recorder ROS parameters YAML file.',
        ),
        Node(
            package='arm_trajectory_record_replay',
            executable='trajectory_recorder_node',
            name='left_trajectory_recorder',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
        Node(
            package='arm_trajectory_record_replay',
            executable='trajectory_recorder_node',
            name='right_trajectory_recorder',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
