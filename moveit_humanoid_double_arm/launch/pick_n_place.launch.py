import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

import xacro
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    gazebo_ros_dir = get_package_share_directory('gazebo_ros')
    package_path = os.path.join(
        get_package_share_directory('moveit_humanoid_double_arm'))

    world_file_name = 'box_pick_n_place.world'
    world_path = os.path.join(package_path, 'worlds', world_file_name)

    # Set the path to the SDF model files.
    gazebo_models_path = os.path.join(package_path, 'models')
    os.environ["GAZEBO_MODEL_PATH"] = gazebo_models_path

    ########### YOU DO NOT NEED TO CHANGE ANYTHING BELOW THIS LINE ##############  
    # Launch configuration variables specific to simulation
    world = LaunchConfiguration('world')

    declare_world_cmd = DeclareLaunchArgument(
    name='world',
    default_value=world_path,
    description='Full path to the world model file to load')

    # Start Gazebo server
    start_gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world}.items())

    start_gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py')
        )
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

    # Load  ExecuteTaskSolutionCapability so we can execute found solutions in simulation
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

    rviz_config_file = (
        get_package_share_directory("moveit_humanoid_double_arm") + "/config/moveit.rviz"
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
    )

    # Static TF
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["--frame-id", "world", "--child-frame-id", "pole_base"],
    )

    # Publish TF
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[
            moveit_config.robot_description,
            {'use_sim_time': True}
        ],
    )
    
    xacro_file = os.path.join(package_path,'config','humanoid_double_arm.urdf.xacro')

    robot_description_raw = xacro.process_file(xacro_file).toxml()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw,
        'use_sim_time': True}]
    )

    # ros2_controllers_path = os.path.join(
    #     get_package_share_directory("moveit_humanoid_double_arm"),
    #     "config",
    #     "ros2_controllers.yaml",
    # )

    # ros2_control_node = Node(
    #     package="controller_manager",
    #     executable="ros2_control_node",
    #     parameters=[ros2_controllers_path],
    #     remappings=[
    #         ("/controller_manager/robot_description", "/robot_description"),
    #     ],
    #     output="both",
    # )

    load_controllers = []
    for controller in [
        "left_arm_controller",
        "right_arm_controller",
        "head_controller",
        "body_controller",
        "joint_state_broadcaster",
    ]:
        load_controllers += [
            ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', format(controller)],
        output='screen'
    )
        ]

    spawn_robot = Node(package='gazebo_ros', executable='spawn_entity.py',
                        arguments=['-entity', 'humanoid_double_arm',
                                   '-topic', '/robot_description',
                                  ],
                        output='screen'
    )

    return LaunchDescription([
        declare_world_cmd,
        start_gazebo_server,
        start_gazebo_client,
        # rviz_node,
        static_tf,
        robot_state_publisher,
        run_move_group_node,
        robot_state_publisher_node,
        # ros2_control_node,
        spawn_robot,
    ]
    + load_controllers
)
