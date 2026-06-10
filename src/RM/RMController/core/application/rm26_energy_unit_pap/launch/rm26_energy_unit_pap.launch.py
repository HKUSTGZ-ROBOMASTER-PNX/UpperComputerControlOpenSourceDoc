import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('rm26_energy_unit_pap'),
        'config',
        'rm26_energy_unit_pap.yaml',
    )

    return LaunchDescription([
        Node(
            package='rm26_energy_unit_pap',
            executable='rm26_energy_unit_pap_node',
            name='rm26_energy_unit_pap',
            parameters=[config_file],
            output='screen',
            emulate_tty=True,
        ),
    ])
