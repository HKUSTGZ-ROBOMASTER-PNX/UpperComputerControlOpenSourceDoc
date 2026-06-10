import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, Command

def generate_launch_description():
    # Get the package directory
    pkg_share = get_package_share_directory('rm_ecat2can')

    config_path = os.path.join(pkg_share, 'config', 'dual_master_config.yaml')

    ld = LaunchDescription()

    # master node
    master_node = Node(
        package='rm_ecat2can',
        executable='rm_ecat2can',
        name='rm_ecat2can_master',
        output='screen',
        parameters=[config_path]
    )
    ld.add_action(master_node)

    return ld
    