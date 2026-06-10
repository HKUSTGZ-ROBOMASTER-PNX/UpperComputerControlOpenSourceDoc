from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch import LaunchDescription
import yaml
import os
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, Command

"""
启动自定义控制器控制部分

"""

def generate_launch_description():
    this_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')
    robot_description_path = os.path.join(
        get_package_share_directory("rm26_custom_controller_v2"),
        "urdf",
        "rm26_custom_controller_v2.urdf",
    )
    
    robot_description_content = Command(['xacro ', robot_description_path])
    
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    params = os.path.join(this_pkg_dir, 'config', 'custom_controller.yaml')

    # 从裁判系统获取消息节点
    rm_ref_custom_controller_state = Node(
        package="rm_custom_controller_state",
        executable='rm_custom_controller_state',
        name="rm_custom_controller_state",
        parameters=[
            params
        ]
    )

    left_arm_custom_controller = Node(
        package="rm_custom_controller",
        executable='rm_custom_controller_node',
        name="rm_left_custom_controller",
        parameters=[
            params,
        ]
    )
    
    right_arm_custom_controller = Node(
        package="rm_custom_controller",
        executable='rm_custom_controller_node',
        name="rm_right_custom_controller",
        parameters=[
            params,
        ]
    )
    
    # pub robot description
    left_arm_custom_controller_description_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="left_arm_robot_state_publisher",
        namespace="left_custom_controller",
        output="screen",
        parameters=[{'robot_description': ParameterValue(robot_description_content, value_type=str)}],
    )
    
    right_arm_custom_controller_description_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="right_arm_robot_state_publisher",
        namespace="right_custom_controller",
        output="screen",
        parameters=[{'robot_description': ParameterValue(robot_description_content, value_type=str)}],
    )
    
    gpio0_gripper_button_node = Node(
        package="rm_button_action",
        executable='rm_button_action',
        name="rm_gpio0_gripper_button",
        parameters=[
            params,
        ]
    )
    
    gpio1_gripper_button_node = Node(
        package="rm_button_action",
        executable='rm_button_action',
        name="rm_gpio1_gripper_button",
        parameters=[
            params,
        ]
    )

    return LaunchDescription([
        rm_ref_custom_controller_state,
        # left_arm_custom_controller,
        right_arm_custom_controller,
        left_arm_custom_controller_description_pub,
        right_arm_custom_controller_description_pub,
        gpio0_gripper_button_node,
        gpio1_gripper_button_node,
    ])