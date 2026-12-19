# Copyright 2026 Mohammed Hany
#
# Licensed under the BSD-3-Clause License.
"""Spawn detroit_arm_description in Gazebo Sim (ros_gz_sim).

ROS 2 Humble + Gazebo Fortress/Harmonic. The URDF is published on
/robot_description by robot_state_publisher and the `create` node spawns it
from that topic, so no `gazebo_ros` (Gazebo Classic) dependency is needed.

    ros2 launch detroit_arm_description gazebo.launch.py
    ros2 launch detroit_arm_description gazebo.launch.py urdf_file:=detroit_dual_arm_test.urdf.xacro
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _create_robot_state_publisher(context, *args, **kwargs):
    """OpaqueFunction to create robot_state_publisher with processed URDF."""
    pkg_share = get_package_share_directory('detroit_arm_description')
    urdf_file = LaunchConfiguration('urdf_file').perform(context)
    xacro_path = os.path.join(pkg_share, 'urdf', urdf_file)
    robot_description = xacro.process_file(xacro_path).toxml()

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        )
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('detroit_arm_description')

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
            'urdf_file',
            default_value='detroit_arm_assembly.urdf.xacro',
            description='Xacro file to process (e.g., detroit_arm_assembly.urdf.xacro '
                        'or detroit_dual_arm_test.urdf.xacro).',
        ),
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

        # Process xacro and create robot_state_publisher via OpaqueFunction
        OpaqueFunction(function=_create_robot_state_publisher),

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
