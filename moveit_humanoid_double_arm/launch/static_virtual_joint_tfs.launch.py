from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_static_virtual_joint_tfs_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("humanoid_double_arm", package_name="moveit_humanoid_double_arm").to_moveit_configs()
    return generate_static_virtual_joint_tfs_launch(moveit_config)
