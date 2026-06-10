from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_moveit_rviz_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("rm26_version2_engineering_model", package_name="rm26_version2_engineering_model_moveit").to_moveit_configs()
    return generate_moveit_rviz_launch(moveit_config)
