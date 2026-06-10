import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('rm_custom_ik_controller'),
        'config',
        'test_config.yaml'
    )
    moveit_pkg_share = get_package_share_directory('rm26_version2_engineering_model_moveit')

    moveit_config = MoveItConfigsBuilder(
        'rm26_version2_engineering_model',
        package_name='rm26_version2_engineering_model_moveit'
    ).robot_description(
        file_path=os.path.join(
            moveit_pkg_share,
            'config',
            'rm26_version2_engineering_model.urdf.xacro'
        ),
        mappings={'use_mock_hardware': 'true'}
    ).robot_description_semantic(
        file_path=os.path.join(moveit_pkg_share, 'config', 'rm26_version2_engineering_model.srdf')
    ).to_moveit_configs()

    node = Node(
        package='rm_custom_ik_controller',
        executable='rm_custom_ik_controller_node',
        name='rm_custom_ik_controller_node',
        output='screen',
        parameters=[
            params_file,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ]
    )

    return LaunchDescription(
        [
            node
        ]
    )
