from launch import LaunchDescription
from launch_ros.actions import Node
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    share_dir = Path(get_package_share_directory("rm_custom_controller"))
    params_file = share_dir / "test" / "single_test" / "params.yaml"
    return LaunchDescription(
        [
            Node(
                package="rm_custom_controller",
                executable="rm_custom_controller_node",
                name="rm_custom_controller",
                parameters=[str(params_file)],
                output="screen",
            )
        ]
    )
