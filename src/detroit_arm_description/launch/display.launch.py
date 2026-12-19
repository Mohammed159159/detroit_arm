# Copyright 2026 Mohammed Hany
#
# Licensed under the BSD-3-Clause License.
"""Visualise detroit_arm_description in RViz2.

Publishes the Xacro-expanded URDF on /robot_description and drives the joints
either with the joint_state_publisher GUI (sliders) or with a plain
joint_state_publisher. If those optional packages are missing the URDF is still
published, so RViz2 shows the model in its zero configuration instead of launch
aborting.

    ros2 launch detroit_arm_description display.launch.py
    ros2 launch detroit_arm_description display.launch.py gui:=false rviz:=false
"""

import os

import xacro
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _package_available(name):
    """True if `name` is installed and discoverable on the ament prefix path."""
    try:
        get_package_share_directory(name)
        return True
    except PackageNotFoundError:
        return False


def generate_launch_description():
    pkg_share = get_package_share_directory('detroit_arm_description')
    xacro_path = os.path.join(
        pkg_share, 'urdf', 'detroit_arm_assembly.urdf.xacro'
    )
    rviz_config_path = os.path.join(pkg_share, 'config', 'display.rviz')

    robot_description = xacro.process_file(xacro_path).toxml()

    has_js_gui = _package_available('joint_state_publisher_gui')
    has_js = _package_available('joint_state_publisher')

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    actions = [
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Use joint_state_publisher_gui (sliders) instead of '
                        'joint_state_publisher (zeros only).',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz2 with config/display.rviz.',
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
    ]

    if has_js_gui:
        actions.append(
            Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                name='joint_state_publisher_gui',
                condition=IfCondition(gui),
            )
        )
    else:
        actions.append(LogInfo(msg=[
            'joint_state_publisher_gui not installed - joint sliders disabled '
            '(sudo apt install ros-humble-joint-state-publisher-gui).'
        ]))

    if has_js:
        actions.append(
            Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher',
                condition=UnlessCondition(gui),
            )
        )

    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_path],
            output='screen',
            condition=IfCondition(rviz),
        )
    )

    return LaunchDescription(actions)
