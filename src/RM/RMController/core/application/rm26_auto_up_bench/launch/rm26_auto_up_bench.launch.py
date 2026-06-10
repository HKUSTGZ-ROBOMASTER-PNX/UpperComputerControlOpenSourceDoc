import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('rm26_auto_up_bench'),
        'config',
        'rm26_auto_up_bench.yaml',
    )

    node = Node(
        package='rm26_auto_up_bench',
        executable='rm26_auto_up_bench_node',
        name='rm26_auto_up_bench',
        parameters=[config_file],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([node])
