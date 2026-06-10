from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_static_virtual_joint_tfs_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("rm26_version2_engineering_model", package_name="rm26_version2_engineering_model_moveit").to_moveit_configs()
    return generate_static_virtual_joint_tfs_launch(moveit_config)
