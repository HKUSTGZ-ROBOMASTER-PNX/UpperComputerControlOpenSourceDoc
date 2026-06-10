from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('keyboard_frame_sender')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')
    
    keyboard_frame_sender_node = Node(
        package='keyboard_frame_sender',
        executable='keyboard_frame_sender_node',
        name='keyboard_frame_sender',
        output='screen',
        parameters=[params_file],
    )
    
    return LaunchDescription([
        keyboard_frame_sender_node
    ])
