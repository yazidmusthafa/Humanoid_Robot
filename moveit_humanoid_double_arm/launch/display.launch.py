import os
from ament_index_python.packages import get_package_share_directory

from launch  import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
import xacro
from moveit_configs_utils import MoveItConfigsBuilder

# Try without Xacro Next time

def generate_launch_description():
    pkg_path = get_package_share_directory('moveit_humanoid_double_arm')
    file_subpath = 'config/humanoid_double_arm.urdf.xacro'
    default_model_path = os.path.join(pkg_path,file_subpath)
    robot_description_raw = xacro.process_file(default_model_path).toxml()
    default_rviz_config_path = os.path.join(pkg_path, 'config/moveit.rviz')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description_raw,
        'use_sim_time': True}]
    )
    moveit_config = (
        MoveItConfigsBuilder("humanoid_double_arm", package_name="moveit_humanoid_double_arm")
        .robot_description(file_path="config/humanoid_double_arm.urdf.xacro")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    move_group_capabilities = {
        "capabilities": "move_group/ExecuteTaskSolutionCapability"
    }

    # Start the actual move_group node/action server
    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            move_group_capabilities,
            {"use_sim_time": True},
        ],
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )

    rviz2_node = Node(
        name='rviz2',
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(name='rvizconfig', default_value=default_rviz_config_path,
                                            description='Absolute path to rviz config file'),
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz2_node,
        run_move_group_node
    ])