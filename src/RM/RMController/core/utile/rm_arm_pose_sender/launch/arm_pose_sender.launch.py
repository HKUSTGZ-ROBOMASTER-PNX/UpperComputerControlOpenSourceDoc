from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    """启动 arm_pose_sender 节点"""
    
    # 获取默认配置文件路径
    config_file = os.path.join(
        get_package_share_directory('rm_arm_pose_sender'),
        'config',
        'poses_example.yaml'
    )
    
    # 创建节点
    right_arm_pose_sender = Node(
        package='rm_arm_pose_sender',
        executable='arm_pose_sender_node',
        name='right_arm_pose_sender',
        parameters=[config_file],
        output='screen',
        emulate_tty=True,
    )

    left_arm_pose_sender = Node(
        package='rm_arm_pose_sender',
        executable='arm_pose_sender_node',
        name='left_arm_pose_sender',
        parameters=[config_file],
        output='screen',
        emulate_tty=True,
    )
    
    return LaunchDescription([
        left_arm_pose_sender,
        right_arm_pose_sender,
    ])
