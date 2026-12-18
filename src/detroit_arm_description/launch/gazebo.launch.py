# Copyright 2026 Mohammed Hany
#
# Licensed under the BSD-3-Clause License.
"""Spawn detroit_arm_description in Gazebo Sim (ros_gz_sim).

ROS 2 Humble + Gazebo Fortress/Harmonic. The URDF is published on
/robot_description by robot_state_publisher and the `create` node spawns it
from that topic, so no `gazebo_ros` (Gazebo Classic) dependency is needed.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('detroit_arm_description')
    urdf_path = os.path.join(pkg_share, 'urdf', 'detroit_arm.urdf')

    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    gz_args = LaunchConfiguration('gz_args')
    entity_name = LaunchConfiguration('entity_name')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'gz_args',
            default_value='-r -v 4 empty.sdf',
            description='Argument string handed to `gz sim` (use a full path '
                        'to load your own world file).',
        ),
        DeclareLaunchArgument(
            'entity_name',
            default_value='detroit_arm',
            description='Name of the spawned model in Gazebo.',
        ),

        gz_sim,

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_detroit_arm',
            output='screen',
            arguments=[
                '-name', entity_name,
                '-topic', 'robot_description',
            ],
        ),

        # /clock is required for use_sim_time to work anywhere in the stack.
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            output='screen',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        ),
    ])
