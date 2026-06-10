from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch_ros.actions import Node
from launch import LaunchDescription
import yaml
import os
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, Command

def generate_launch_description():
    
    controller_config_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'config', 'ros2_controllers.yaml')
    pose_setter_config = os.path.join(controller_config_pkg_dir, 'config', 'pose_set.yaml')

    left_arm_help_grasp_pose_sender = Node(
        package='rm_arm_pose_sender',
        executable='arm_pose_sender_node',
        name='left_arm_help_grasp_pose_sender',
        parameters=[pose_setter_config],
        output='screen',
        emulate_tty=True,
    )
    
    # right_arm_help_grasp_pose_sender = Node(
    #     package='rm_arm_pose_sender',
    #     executable='arm_pose_sender_node',
    #     name='right_arm_help_grasp_pose_sender',
    #     parameters=[pose_setter_config],
    #     output='screen',
    #     emulate_tty=True,
    # )
    
    return LaunchDescription([
        left_arm_help_grasp_pose_sender,
        # right_arm_help_grasp_pose_sender,
    ])