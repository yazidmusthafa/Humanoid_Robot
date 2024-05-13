import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import (OnProcessStart, OnProcessExit)
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node

import xacro
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch'), '/gazebo.launch.py']),
    )

    package_path = os.path.join(
        get_package_share_directory('moveit_humanoid_double_arm'))
    
    xacro_file = os.path.join(package_path,'config','humanoid_double_arm.urdf.xacro')

    robot_description_raw = xacro.process_file(xacro_file).toxml()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw,
        'use_sim_time': True}]
    )

    # load_joint_state_broadcaster = ExecuteProcess(
    #     cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'joint_state_broadcaster'],
    #     output='screen'
    # )

    # load_left_arm_controller = ExecuteProcess(
    #     cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'left_arm_controller'],
    #     output='screen'
    # )

    # load_right_arm_controller = ExecuteProcess(
    #     cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'right_arm_controller'],
    #     output='screen'
    # )

    # load_head_controller = ExecuteProcess(
    #     cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'head_controller'],
    #     output='screen'
    # )

    # load_body_controller = ExecuteProcess(
    #     cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'body_controller'],
    #     output='screen'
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
        # RegisterEventHandler(
        #     event_handler=OnProcessExit(
        #         target_action=spawn_robot,
        #         on_exit=[load_controllers],
        #     )
        # ),
        # RegisterEventHandler(
        #     event_handler=OnProcessExit(
        #         target_action=load_joint_state_broadcaster,
        #         on_exit=[load_left_arm_controller],
        #     )
        # ),
        # RegisterEventHandler(
        #     event_handler=OnProcessExit(
        #         target_action=load_left_arm_controller,
        #         on_exit=[load_right_arm_controller],
        #     )
        # ),
        # RegisterEventHandler(
        #     event_handler=OnProcessExit(
        #         target_action=load_right_arm_controller,
        #         on_exit=[load_head_controller],
        #     )
        # ),
        # RegisterEventHandler(
        #     event_handler=OnProcessExit(
        #         target_action=load_head_controller,
        #         on_exit=[load_body_controller],
        #     )
        # ),
        gazebo,
        robot_state_publisher_node,
        spawn_robot,
    ]
    + load_controllers
)
