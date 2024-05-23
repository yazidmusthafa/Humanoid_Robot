from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("humanoid_double_arm", package_name="moveit_humanoid_double_arm").to_moveit_configs()
    try:
        # MoveGroupInterface demo executable
        move_group_demo = Node(
            name="box_pick_n_place",
            package="moveit_humanoid_double_arm",
            executable="box_pick_n_place",
            output="screen",
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                {"use_sim_time": True},
            ],
        )
    except Exception as e:
        print("Error-----------------: ",e)

    return LaunchDescription([move_group_demo])