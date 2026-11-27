"""Autonomous navigation: Gazebo + RViz open together, Nav2 starts once the robot is up.

    ros2 launch chassis_description navigation.launch.py              # college floor, saved map + AMCL
    ros2 launch chassis_description navigation.launch.py slam:=true   # build the map while navigating
    ros2 launch chassis_description navigation.launch.py world:=house.world   # the house (house_map)
    ros2 launch chassis_description navigation.launch.py map:=/full/path/to/my_map.yaml

map:=auto uses maps/<world>_map.yaml (college_map.yaml, house_map.yaml ...).
If that map is missing, it switches to slam:=true by itself.
In RViz: "Nav2 Goal" -> click-drag on the map.
"""
import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from chassis_description.world_info import map_name, spawn_pose

PKG = 'chassis_description'


def start_nav2(context):
    pkg_path = get_package_share_directory(PKG)
    nav2_dir = get_package_share_directory('nav2_bringup')

    slam = LaunchConfiguration('slam').perform(context).lower() in ('true', '1', 'yes')
    world = LaunchConfiguration('world').perform(context)
    map_yaml = LaunchConfiguration('map').perform(context).strip()
    if map_yaml.lower() in ('', 'auto'):
        map_yaml = os.path.join(pkg_path, 'maps', map_name(world) + '.yaml')
    map_yaml = os.path.expanduser(map_yaml)
    pose = [LaunchConfiguration(k).perform(context).strip() for k in ('x', 'y', 'yaw')]
    pose = [str(d) if v.lower() in ('', 'auto') else v for v, d in zip(pose, spawn_pose(world))]
    params_file = LaunchConfiguration('params_file').perform(context)

    actions = []
    if not slam and not os.path.isfile(map_yaml):
        actions.append(LogInfo(msg=(
            '\n\n*** No saved map at ' + map_yaml + '\n'
            '*** Switching to SLAM: the map is built while the robot drives.\n'
            '*** Save it later with:  ros2 run chassis_description save_map\n')))
        slam = True

    # Resolve $(find-pkg-share ...) in the params file ourselves (works on every Jazzy release)
    with open(params_file) as f:
        text = f.read().replace('$(find-pkg-share chassis_description)', pkg_path)
    # AMCL starts where the robot was spawned
    text = re.sub(r'(initial_pose:\s*\n\s*x:\s*)\S+(\s*\n\s*y:\s*)\S+(\s*\n\s*z:\s*\S+\s*\n\s*yaw:\s*)\S+',
                  lambda m: m.group(1) + pose[0] + m.group(2) + pose[1] + m.group(3) + pose[2], text)
    resolved = os.path.join(tempfile.gettempdir(), 'chassis_description_nav2_params.yaml')
    with open(resolved, 'w') as f:
        f.write(text)

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'slam': 'True' if slam else 'False',
            'map': map_yaml,
            'use_sim_time': 'True',
            'params_file': resolved,
            'autostart': 'True',
        }.items())

    actions.append(LogInfo(msg='Nav2 mode: ' + ('SLAM (map built while driving)' if slam
                                               else 'saved map ' + map_yaml)))
    # Gazebo needs a few seconds to spawn the robot and start /clock, /tf and /scan
    actions.append(TimerAction(period=8.0, actions=[nav2]))
    return actions


def generate_launch_description():
    pkg_path = get_package_share_directory(PKG)

    # scoped=True: the arguments given to gazebo.launch.py (e.g. its rviz:=false)
    # must not leak back into this file - that switched our own RViz off.
    sim = GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_path, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'yaw': LaunchConfiguration('yaw'),
            'headless': LaunchConfiguration('headless'),
            'rviz': 'false',            # the navigation RViz view is started below
        }.items())])

    # RViz opens straight away, together with Gazebo
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_path, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='college.world'),
        DeclareLaunchArgument('x', default_value='auto', description='auto = start point of the world'),
        DeclareLaunchArgument('y', default_value='auto'),
        DeclareLaunchArgument('yaw', default_value='auto'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = Gazebo without its window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='true = build the map while navigating'),
        DeclareLaunchArgument(
            'map', default_value='auto',
            description='Saved map (.yaml) to navigate on; auto = maps/<world>_map.yaml'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(pkg_path, 'config', 'nav2_params.yaml')),
        sim,
        rviz,
        OpaqueFunction(function=start_nav2),
    ])
