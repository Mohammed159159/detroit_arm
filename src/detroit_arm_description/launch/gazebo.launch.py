# Copyright 2026 Mohammed Hany
#
# Licensed under the BSD-3-Clause License.
"""Spawn detroit_arm_description in Gazebo Sim (ros_gz_sim).

ROS 2 Humble + Gazebo Fortress/Harmonic. The URDF is expanded from xacro and
published on /robot_description by robot_state_publisher. By default the model
is anchored to the Gazebo `world` frame (`fix_to_world:=true`) at height `z`
so the arm hangs cleanly above the ground plane instead of falling into it
(unfixed triangle-mesh collisions at z=0 stall DART contact resolution).

    ros2 launch detroit_arm_description gazebo.launch.py
    ros2 launch detroit_arm_description gazebo.launch.py urdf:=detroit_dual_arm
"""

import os
import tempfile
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_root_link(urdf_xml):
    """Return the name of the unique root link in a URDF XML string."""
    root = ET.fromstring(urdf_xml)
    links = [el.attrib['name'] for el in root.findall('link')]
    children = {
        joint.find('child').attrib['link']
        for joint in root.findall('joint')
        if joint.find('child') is not None
    }
    roots = [name for name in links if name not in children]
    if not roots:
        raise RuntimeError('URDF has no root link.')
    return roots[0]


def _attach_to_world(urdf_xml, x, y, z):
    """Inject a fixed `world` -> root_link joint for Gazebo-only spawning."""
    root = ET.fromstring(urdf_xml)
    if any(el.attrib.get('name') == 'world' for el in root.findall('link')):
        return urdf_xml
    root_link = _find_root_link(urdf_xml)
    world_link = ET.Element('link', {'name': 'world'})
    world_joint = ET.Element('joint', {'name': 'world_fixed_joint', 'type': 'fixed'})
    ET.SubElement(world_joint, 'origin', {'xyz': f'{x} {y} {z}', 'rpy': '0 0 0'})
    ET.SubElement(world_joint, 'parent', {'link': 'world'})
    ET.SubElement(world_joint, 'child', {'link': root_link})
    root.insert(0, world_link)
    root.insert(1, world_joint)
    return ET.tostring(root, encoding='unicode', xml_declaration=True)


def _append_xacro_extension(filename):
    """Append .urdf.xacro if not already present."""
    if not filename.endswith('.urdf.xacro'):
        filename += '.urdf.xacro'
    return filename


def _create_robot_and_spawner(context, *args, **kwargs):
    """Expand xacro, publish /robot_description, and spawn the model in Gazebo."""
    pkg_share = get_package_share_directory('detroit_arm_description')
    urdf = LaunchConfiguration('urdf').perform(context)
    urdf_path = _append_xacro_extension(urdf)
    xacro_path = os.path.join(pkg_share, 'urdf', urdf_path)
    entity_name = LaunchConfiguration('entity_name').perform(context)
    fix_to_world = LaunchConfiguration('fix_to_world').perform(context).lower() == 'true'
    x = LaunchConfiguration('x').perform(context)
    y = LaunchConfiguration('y').perform(context)
    z = LaunchConfiguration('z').perform(context)

    robot_description = xacro.process_file(xacro_path).toxml()

    spawn_xml = _attach_to_world(robot_description, x, y, z) if fix_to_world else robot_description
    with tempfile.NamedTemporaryFile(
        mode='w', suffix='.urdf', prefix='detroit_gz_', delete=False
    ) as tmp:
        tmp.write(spawn_xml)
        spawn_urdf_path = tmp.name

    create_args = ['-name', entity_name, '-file', spawn_urdf_path]
    if not fix_to_world:
        create_args.extend(['-x', x, '-y', y, '-z', z])

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True,
            }],
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_detroit_arm',
            output='screen',
            arguments=create_args,
        ),
    ]


def generate_launch_description():
    gz_args = LaunchConfiguration('gz_args')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ),
        launch_arguments={
            'gz_args': gz_args,
            'on_exit_shutdown': 'true',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'urdf',
            default_value='detroit_arm_assembly',
            description='Xacro filename without extension (e.g., detroit_arm_assembly '
                        'or detroit_dual_arm). The launch will append .urdf.xacro automatically.',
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
        DeclareLaunchArgument(
            'fix_to_world',
            default_value='true',
            description='Anchor the root link to Gazebo `world` via a fixed joint '
                        'so the arm does not fall into the ground plane.',
        ),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn X position (m).'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn Y position (m).'),
        DeclareLaunchArgument(
            'z',
            default_value='1.0',
            description='Spawn Z position (m).',
        ),

        gz_sim,

        OpaqueFunction(function=_create_robot_and_spawner),

        # /clock is required for use_sim_time to work anywhere in the stack.
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            output='screen',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        ),
    ])
