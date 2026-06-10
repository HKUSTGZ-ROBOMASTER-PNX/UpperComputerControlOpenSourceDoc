from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('rm26_energy_unit_pap'),
        'config',
        'rm26_energy_unit_pap.yaml'
    )
    
    robot_description_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')
    
    moveit_config = (MoveItConfigsBuilder("rm26_version2_engineering_model", package_name="rm26_version2_engineering_model_moveit")
                     .robot_description(
                         file_path=os.path.join(robot_description_pkg_dir, "config", "rm26_version2_engineering_model.urdf.xacro"),
                         mappings={"use_mock_hardware":  "false"})
                     .robot_description_semantic(
                         file_path=os.path.join(robot_description_pkg_dir, "config", "rm26_version2_engineering_model.srdf")
                     )
                     .to_moveit_configs())


    left_node = Node(
        package='rm26_energy_unit_pap',
        executable='rm26_energy_unit_pap_node',
        name='left_auto_gripper',
        parameters=[
            config_file,
            moveit_config.to_dict(),
        ],
        output='screen',
        emulate_tty=True,
    )
    
    right_node = Node(
        package='rm26_energy_unit_pap',
        executable='rm26_energy_unit_pap_node',
        name='right_auto_gripper',
        parameters=[
            config_file,
            moveit_config.to_dict(),
        ],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        # left_node,
        right_node,
    ])
