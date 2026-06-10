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
    robot_description_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')
    xacro_file = os.path.join(robot_description_pkg_dir, 'config', 'rm26_version2_engineering_model.urdf.xacro')
    robot_description_content = Command(['xacro', ' ', xacro_file, ' ', 'use_mock_hardware:=false'])
    
    ref_config_dir =  os.path.join(robot_description_pkg_dir, 'config', 'ref.yaml')

    controller_config_pkg_dir = get_package_share_directory('rm26_version2_engineering_model_moveit')
    controller_config_file = os.path.join(controller_config_pkg_dir, 'config', 'ros2_controllers.yaml')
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

            # chassis
            "chasis_power_controller",
            "chasis_pid_controller",
            "mcknum_controller",

            # left arm

            "left_end_differential_controller",
            "left_rm_mit_controller",
            "left_arm_control_group_controller",

            # right arm
            "right_end_differential_controller",
            "right_rm_mit_controller",
            "right_arm_control_group_controller",
            
            # right gripper
            "right_gripper_controller",
            
            # left gripper
            "left_gripper_controller",
            
            # joint state broadcaster
            "joint_state_broadcaster",

            '--param-file',
            controller_config_file
            ],
    )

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
    
    left_gripper_open_close_trigger = Node(
        package="rm_button_action",
        executable='rm_button_action',
        name="left_gripper_open_close_trigger",
        parameters=[
            ref_config_dir,
        ]
    )
    
    right_gripper_open_close_trigger = Node(
        package="rm_button_action",
        executable='rm_button_action',
        name="right_gripper_open_close_trigger",
        parameters=[
            ref_config_dir,
        ]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        output='screen',
        parameters=[{'robot_description': robot_description_content}]
    )

    return LaunchDescription([
        robot_state_publisher_node,
        controller_manager_node,

        ros2_controllers,

        remote_controller_node,
        rm_manager,
        left_gripper_open_close_trigger,
        right_gripper_open_close_trigger,
        
        right_arm_pose_sender,
        left_arm_pose_sender,
        arm_pose_pass_fluctuate_trigger,
        # rviz,
    ])
    
    