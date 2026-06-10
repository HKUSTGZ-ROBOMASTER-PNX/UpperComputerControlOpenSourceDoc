from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_mounts_yaml = PathJoinSubstitution(
        [FindPackageShare('arm_trajectory_record_replay'), 'config', 'player_mounts_example.yaml']
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mounts_yaml_path',
            default_value=default_mounts_yaml,
            description='Path to mounts YAML file that declares trajectory services.',
        ),
        Node(
            package='arm_trajectory_record_replay',
            executable='trajectory_player_node',
            name='trajectory_player',
            output='screen',
            parameters=[{
                'mounts_yaml_path': LaunchConfiguration('mounts_yaml_path'),
            }],
        ),
    ])
