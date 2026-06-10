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

def get_custom_controller_launch() -> list[Node]:
    custom_controller_config = os.path.join(
        get_package_share_directory('rm26_version3_engineering_model_moveit'),
        'config',
        'custom_controller.yaml'
    )
    
    return [
        Node(
            package='rm_custom_controller',
            executable='rm_custom_controller_node',
            name='rm_custom_controller',
            parameters=[custom_controller_config],
            output='screen',
        ),

        Node(
            package='rm_custom_controller_state',
            executable='rm_custom_controller_state',
            name='rm_custom_controller_state',
            parameters=[custom_controller_config],
            output='screen',
        ),
        
        Node(
            package="rm_button_action",
            executable='rm_button_action',
            name='rm_custom_controller_enable_trigger',
            parameters=[
                custom_controller_config
            ]
        )
    ]
    
def get_auto_up_bench_launch() -> list[Node]:
    auto_up_bench_config = os.path.join(
        get_package_share_directory('rm26_version3_engineering_model_moveit'),
        'config',
        'auto_up_bench.yaml'
    )
    
    return [
        Node(
            package='rm26_auto_up_bench',
            executable='rm26_auto_up_bench_node',
            name='auto_up_bench',
            parameters=[auto_up_bench_config],
            output='screen',
        ),
        
        Node(
            package='rm_bool_trigger_service_caller',
            executable='rm_bool_trigger_service_caller_node',
            name='auto_up_bench_trigger',
            parameters=[auto_up_bench_config],
            output='screen',
        )
    ]

def get_auto_pap_launch() -> list[Node]:
    package_share_dir = get_package_share_directory('rm26_version3_engineering_model_moveit')
    config_file = os.path.join(
        package_share_dir,
        'config',
        'auto_pap_energy_unit.yaml',
    )
    trajectory_dir = os.path.join(package_share_dir, 'config', 'trajectory')

    def energy_unit_trajectory_params(name: str) -> dict[str, str]:
        base_dir = os.path.join(trajectory_dir, 'energy_unit_auto_pap', name)
        return {
            'move_to_energy_unit_trajectory_file': os.path.join(
                base_dir, 'move_to_energy_unit.yaml'),
            'take_out_energy_unit_trajectory_file': os.path.join(
                base_dir, 'take_out_energy_unit.yaml'),
            'place_energy_unit_trajectory_file': os.path.join(
                base_dir, 'place_energy_unit.yaml'),
            'restore_trajectory_file': os.path.join(base_dir, 'restore.yaml'),
        }

    return [
        Node(
            package='rm26_energy_unit_pap',
            executable='rm26_energy_unit_pap_node',
            name='left_energy_unit_pap',
            parameters=[
                config_file,
                energy_unit_trajectory_params('left_energy_unit_pap'),
            ],
            output='screen',
            emulate_tty=True,
        ),
        Node(
            package='rm26_energy_unit_pap',
            executable='rm26_energy_unit_pap_node',
            name='right_down_energy_unit_pap',
            parameters=[
                config_file,
                energy_unit_trajectory_params('right_down_energy_unit_pap'),
            ],
            output='screen',
            emulate_tty=True,
        ),
        Node(
            package='rm26_energy_unit_pap',
            executable='rm26_energy_unit_pap_node',
            name='right_up_energy_unit_pap',
            parameters=[
                config_file,
                energy_unit_trajectory_params('right_up_energy_unit_pap'),
            ],
            output='screen',
            emulate_tty=True,
        ),
        Node(
            package='rm_arm_pose_sender',
            executable='arm_pose_sender_node',
            name='get_outside_energy_unit_pose_sender',
            parameters=[config_file],
            output='screen',
            emulate_tty=True,
        ),
    ]

def get_ui_launch() -> list[Node]:
    ui_config = os.path.join(
        get_package_share_directory('rm26_version3_engineering_model_moveit'),
        'config',
        'ui.yaml'
    )

    return [
        Node(
            package="rm_ui",
            executable="rm_ui",
            name="rm_ui",
            parameters=[
                ui_config
            ]
        ),
        Node(
            package="rm_bool_trigger_service_caller",
            executable='rm_bool_trigger_service_caller_node',
            name='ui_redraw_trigger',
            parameters=[
                ui_config
            ]
        ),
        Node(
            package='rm26_ui_hub',
            executable='master_slave_arm_ui_node',
            name='master_slave_arm_ui',
            output='screen',
            parameters=[ui_config],
        ),
        Node(
            package='rm26_ui_hub',
            executable='string_topic_ui_node',
            name='arm_control_model_ui',
            output='screen',
            parameters=[ui_config],
        ),
        Node(
            package='rm26_ui_hub',
            executable='chassis_control_source_ui_node',
            name='chassis_control_source_ui',
            output='screen',
            parameters=[ui_config],
        ),
        # Node(
        #     package='rm26_ui_hub',
        #     executable='supporter_state_ui_node',
        #     name='supporter_state_ui',
        #     output='screen',
        #     parameters=[ui_config],
        # ),
        Node(
            package='rm26_ui_hub',
            executable='energy_unit_control_ui_node',
            name='energy_unit_control_ui',
            output='screen',
            parameters=[ui_config],
        ),
        Node(
            package='rm26_ui_hub',
            executable='gripper_state_ui_node',
            name='gripper_state_ui',
            output='screen',
            parameters=[ui_config],
        ),
        Node(
            package='rm26_ui_hub',
            executable='line_ui_node',
            name='line_ui',
            output='screen',
            parameters=[ui_config],
        )
    ]

def generate_launch_description():
    robot_description_pkg_dir = get_package_share_directory('rm26_version3_engineering_model_moveit')
    xacro_file = os.path.join(robot_description_pkg_dir, 'config', 'rm26_version3_engineering_model.urdf.xacro')
    robot_description_content = Command(['xacro', ' ', xacro_file, ' ', 'use_mock_hardware:=false'])
    
    ref_config_dir =  os.path.join(robot_description_pkg_dir, 'config', 'ref.yaml')
    trajectory_sender_config_dir = os.path.join(robot_description_pkg_dir, 'config', 'trajectory_sender.yaml')

    controller_config_pkg_dir = get_package_share_directory('rm26_version3_engineering_model_moveit')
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

            # arm

            "end_differential_controller",
            "rm_mit_controller",
            "arm_control_group_controller",

            # gripper
            "gripper_controller",
            
            # supporter
            # "left_supporter_controller",
            # "right_supporter_controller",
            
            "image_pitch_controller",
            "remote_image_pitch_controller",
            
            # joint state broadcaster
            "joint_state_broadcaster",

            '--param-file',
            controller_config_file
            ],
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
    
    gripper_open_close_trigger = Node(
        package="rm_button_action",
        executable='rm_button_action',
        name='gripper_open_close_trigger',
        parameters=[
            ref_config_dir
        ]
    )
    
    keyboard_gripper_open_close_trigger = Node(
        package="rm_button_action",
        executable='rm_button_action',
        name='keyboard_gripper_open_close_trigger',
        parameters=[
            ref_config_dir
        ]
    )
    
    arm_pose_sender = Node(
        package='rm_arm_pose_sender',
        executable='arm_pose_sender_node',
        name='arm_pose_sender',
        parameters=[ref_config_dir],
        output='screen',
        emulate_tty=True,
    )
    
    arm_pose_pass_fluctuate_trigger = Node(
        package="rm_button_action",
        executable='rm_button_action',
        name="arm_pose_pass_fluctuate_trigger",
        parameters=[
            ref_config_dir,
        ]
    )
    

    pass_fluctuate_pose_trigger = Node(
        package='rm_button_action',
        executable='rm_button_action',
        name='pass_fluctuate_pose_trigger',
        parameters=[ref_config_dir],
        output='screen',
        emulate_tty=True,
    )
    
    home_pose_trigger = Node(
        package='rm_button_action',
        executable='rm_button_action',
        name='home_pose_trigger',
        parameters=[ref_config_dir],
        output='screen',
        emulate_tty=True,
    )
    
    hide_armour_trigger = Node(
        package='rm_button_action',
        executable='rm_button_action',
        name='hide_armour_trigger',
        parameters=[ref_config_dir],
        output='screen',
        emulate_tty=True,
    )
    
    # supporter_control_trigger = Node(
    #     package="rm_button_action",
    #     executable='rm_button_action',
    #     name="supporter_control_trigger",
    #     parameters=[
    #         ref_config_dir,
    #     ]
    # )
    
    
    
    trajectory_sender = Node(
        package='arm_trajectory_record_replay',
        executable='trajectory_player_node',
        name='trajectory_sender',
        output='screen',
        parameters= [
            {"mounts_yaml_path" : trajectory_sender_config_dir}
        ],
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
        gripper_open_close_trigger,
        keyboard_gripper_open_close_trigger,
        arm_pose_sender,
        arm_pose_pass_fluctuate_trigger,
        home_pose_trigger,
        pass_fluctuate_pose_trigger,
        hide_armour_trigger,
        
        # supporter_zero_trigger,
        # supporter_control_trigger,
        
        trajectory_sender,
        *get_custom_controller_launch(),
        # *get_auto_up_bench_launch(),
        *get_auto_pap_launch(),
        *get_ui_launch(),
        
        # rviz,
    ])
    
    
