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
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils.launches import generate_move_group_launch, generate_moveit_rviz_launch
import os
from moveit_configs_utils.launch_utils import (
    add_debuggable_node,
    DeclareBooleanLaunchArg,
)
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_param_builder import ParameterBuilder

def generate_launch_description():
    robot_description_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')

    moveit_config = (MoveItConfigsBuilder("rm26_version2_engineering_model", package_name="rm26_version2_engineering_model_moveit")
                     .robot_description(
                         file_path=os.path.join(robot_description_pkg_dir, "config", "rm26_version2_engineering_model.urdf.xacro"),
                         mappings={"use_mock_hardware":  "false"})
                     .robot_description_semantic(
                         file_path=os.path.join(robot_description_pkg_dir, "config", "rm26_version2_engineering_model.srdf")
                     )
                     .to_moveit_configs())
    
    servo_params = os.path.join(
        robot_description_pkg_dir,
        "config",
        "moveit_servo.yaml",
    )
    ld = LaunchDescription()
    
    left_servo_node = Node(
        package="moveit_servo",
        executable = "servo_node",
        name="left_arm_servo",
        parameters=[
            servo_params,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
        output="screen",
    )
    
    right_servo_node = Node(
        package="moveit_servo",
        executable = "servo_node",
        name="right_arm_servo",
        parameters=[
            servo_params,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
        output="screen",
    )
    
    
    return LaunchDescription([
        left_servo_node,
        # right_servo_node,
    ])