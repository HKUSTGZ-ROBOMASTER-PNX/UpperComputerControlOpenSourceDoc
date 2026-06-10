from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch import LaunchDescription
from launch.conditions import IfCondition
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils.launches import generate_move_group_launch, generate_moveit_rviz_launch
import os
from moveit_configs_utils.launch_utils import (
    add_debuggable_node,
    DeclareBooleanLaunchArg,
)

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

    this_package_path = get_package_share_directory("test_rm26_version1_engineering_model")

    ld = LaunchDescription()

    controller_config_file = os.path.join(this_package_path , "config" , "ros2_controllers.mock.yaml")
    # controller_config_file = os.path.join(this_package_path , "config" , "ros2_controllers.yaml")


    moveit_config = (MoveItConfigsBuilder("rm26_version1_engineering_model", package_name="test_rm26_version1_engineering_model")
                    #  .robot_description(mappings={"use_mock_hardware": "false" })
                     .robot_description(
                         file_path=os.path.join(this_package_path, "config", "rm26_version1_engineering_model.xacro"),
                         mappings={"use_mock_hardware":  "true"})
                     .robot_description_semantic(
                         file_path=os.path.join(this_package_path, "config", "rm26_version1_engineering_model.srdf")
                     )
                     .to_moveit_configs())

    with open(controller_config_file, 'r') as file:
        controllers_yaml = yaml.safe_load(file)

    all_controller_names = list((controllers_yaml
                     .get('controller_manager', {})
                     .get("ros__parameters", {})
                    ).keys())
    need_activate_controllers = [name for name in all_controller_names if name not in ["update_rate"]]


    ld.add_action(DeclareLaunchArgument("publish_frequency", default_value="15.0"))
    ld.add_action(
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[
                moveit_config.robot_description,
                {
                    'publish_frequency': LaunchConfiguration('publish_frequency'),
                }
            ],
            output='screen'
        )
    )

    ld.add_action(
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                {"cpu_affinity" : 1},
                {"thread_priority" : 99}
            ],
            remappings=[
                ("~/robot_description", "/robot_description"),
            ],
        )
    )

    print(f"controllers : {need_activate_controllers}")

    need_activate_controllers_str = ' '.join(need_activate_controllers)

    print(f"need_activate_controllers_str : {need_activate_controllers_str}")

    ld.add_action(

        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                *need_activate_controllers,
                '--param-file',
                controller_config_file,
            ],
            output="screen",
        )
    )
    
    # 裁判系统与图传通信

    # ld.add_action(
    #     Node(
    #         package="rm_manager",
    #         executable="rm_manager",
    #         parameters=[
    #             # {"referee_port": "None"}
    #         ]
    #     )
    # )

    # ld.add_action(
    #     Node(
    #         package="remote_controller",
    #         executable="remote_controller",
    #         parameters=[
    #             {"max_x" : 3.0},
    #             {"max_y" : 3.0},
    #             {"max_z" : 4.0},
    #             {"delta_x" : 3.0},
    #             {"delta_y" : 3.0},
    #         ]
    #     )
    # )

    get_moveit_launch_config(ld, moveit_config)

    return ld
