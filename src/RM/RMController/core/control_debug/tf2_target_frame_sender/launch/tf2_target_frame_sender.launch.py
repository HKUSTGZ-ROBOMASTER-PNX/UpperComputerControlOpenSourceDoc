from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('tf2_target_frame_sender')
    default_params = os.path.join(pkg_share, 'config', 'params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Parameter file path for tf2 target frame sender'
        ),
        Node(
            package='tf2_target_frame_sender',
            executable='tf2_target_frame_sender_node',
            name='tf2_target_frame_sender',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
        Node(
            package='tf2_target_frame_sender',
            executable='tf2_target_frame_sender_node',
            name='tf22_target_frame_sender',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
