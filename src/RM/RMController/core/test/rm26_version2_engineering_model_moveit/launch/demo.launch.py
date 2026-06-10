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

def get_ref_launch(ld : LaunchDescription):
    robot_description_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')
    xacro_file = os.path.join(robot_description_pkg_dir, 'config', 'rm26_version2_engineering_model.urdf.xacro')
    robot_description_content = Command(['xacro', ' ', xacro_file, ' ', 'use_mock_hardware:=false'])
    
    ref_config_dir =  os.path.join(robot_description_pkg_dir, 'config', 'ref.yaml')

    controller_config_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'config', 'ros2_controllers.yaml')

    pose_setter_config = os.path.join(controller_config_pkg_dir, 'config', 'pose_set.yaml')
    right_arm_pose_sender = Node(
        package='rm_arm_pose_sender',
        executable='arm_pose_sender_node',
        name='right_arm_pose_sender',
        parameters=[pose_setter_config],
        output='screen',
        emulate_tty=True,
    )

    left_arm_pose_sender = Node(
        package='rm_arm_pose_sender',
        executable='arm_pose_sender_node',
        name='left_arm_pose_sender',
        parameters=[pose_setter_config],
        output='screen',
        emulate_tty=True,
    )
    
    arm_pose_pass_fluctuate_trigger = Node(
        package="rm_button_action",
        executable='rm_button_action',
        name="arm_pose_pass_fluctuate_trigger",
        parameters=[
            pose_setter_config,
        ]
    )


    remote_controller_node = Node(
        package="remote_controller",
        executable="remote_controller",
        parameters=[
            ref_config_dir
        ]
    )

    rm_manager = Node(
        package="rm_manager",
        executable="rm_manager",
        parameters=[
            ref_config_dir
        ]
    )

    ld.add_action(right_arm_pose_sender)
    ld.add_action(left_arm_pose_sender)
    ld.add_action(arm_pose_pass_fluctuate_trigger)
    ld.add_action(remote_controller_node)
    ld.add_action(rm_manager)

def get_moveit_launch_config(ld : LaunchDescription, moveit_config):

    ld.add_action(DeclareBooleanLaunchArg("use_rviz", default_value=True))

    launch_move_group = generate_move_group_launch(moveit_config)

    for action in launch_move_group.entities:
        ld.add_action(action)

    # Run Rviz and load the default config to see the state of the move_group node
    launch_rviz = generate_moveit_rviz_launch(moveit_config)

    for action in launch_rviz.entities:
        ld.add_action(action)

def generate_launch_description():
    robot_description_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')
    xacro_file = os.path.join(robot_description_pkg_dir, 'config', 'rm26_version2_engineering_model.urdf.xacro')
    robot_description_content = Command(['xacro', ' ', xacro_file, ' ', 'use_mock_hardware:=true'])

    controller_config_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'config', 'ros2_controllers.mock.yaml')

    moveit_config = (MoveItConfigsBuilder("rm26_version2_engineering_model", package_name="rm26_version2_engineering_model_moveit")
                     .robot_description(
                         file_path=os.path.join(robot_description_pkg_dir, "config", "rm26_version2_engineering_model.urdf.xacro"),
                         mappings={"use_mock_hardware":  "true"})
                     .robot_description_semantic(
                         file_path=os.path.join(robot_description_pkg_dir, "config", "rm26_version2_engineering_model.srdf")
                     )
                     .to_moveit_configs())

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content}],
        output='screen'
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
                controller_config_file,
                {"cpu_affinity" : 1},
                {"thread_priority" : 99}
            ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output='screen'
    )

    ros2_controllers = Node(
        package='controller_manager',
        executable='spawner',
        name="spawner",
        arguments=[

            "left_arm_control_group_controller",
            "right_arm_control_group_controller",
            "left_gripper_group_controller",
            "right_gripper_group_controller",
            "joint_state_broadcaster",

            '--param-file',
            controller_config_file
            ],
    )
    ld = LaunchDescription([
        robot_state_publisher_node,
        controller_manager_node,

        ros2_controllers,
    ])

    get_moveit_launch_config(ld, moveit_config)
    
    get_ref_launch(ld)


    return ld