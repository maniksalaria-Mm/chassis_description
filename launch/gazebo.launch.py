"""Gazebo Harmonic + robot + ROS bridge (+ RViz).

    ros2 launch chassis_description gazebo.launch.py                     # college floor
    ros2 launch chassis_description gazebo.launch.py world:=house.world
    ros2 launch chassis_description gazebo.launch.py x:=10.0 y:=0.0 rviz:=false

x/y/yaw default to the start point of the chosen world (chassis_description/world_info.py).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node

from chassis_description.world_info import spawn_pose


def resolve_pose(context):
    """x/y/yaw:=auto -> the start point of the world being launched."""
    world = LaunchConfiguration('world').perform(context)
    default = spawn_pose(world)
    pose = []
    for key, d in zip(('x', 'y', 'yaw'), default):
        v = LaunchConfiguration(key).perform(context).strip()
        pose.append(str(d) if v.lower() in ('', 'auto') else v)
    return pose


def spawn(context):
    x, y, yaw = resolve_pose(context)
    return [Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'chassis_bot',
                   '-x', x, '-y', y, '-z', '0.1', '-Y', yaw],
        output='screen')]


def generate_launch_description():
    pkg_path = get_package_share_directory('chassis_description')

    with open(os.path.join(pkg_path, 'urdf', 'chassis.urdf'), 'r') as f:
        robot_description = f.read()

    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    world_path = PathJoinSubstitution([pkg_path, 'worlds', world])

    # lets Gazebo find package://chassis_description/meshes/*.stl
    resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg_path))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'),
                         'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [PythonExpression(
                              ["'-r -s --headless-rendering ' if '", LaunchConfiguration('headless'),
                               "'.lower() == 'true' else '-r '"]), world_path],
                          'on_exit_shutdown': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(pkg_path, 'config', 'bridge.yaml'),
                     'use_sim_time': True}],
        output='screen')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='college.world',
                              description='World file name inside the worlds/ folder'),
        DeclareLaunchArgument('x', default_value='auto', description='auto = start point of the world'),
        DeclareLaunchArgument('y', default_value='auto'),
        DeclareLaunchArgument('yaw', default_value='auto'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = run Gazebo without its window (server only)'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(pkg_path, 'rviz', 'gazebo.rviz')),
        resource_path,
        gazebo,
        robot_state_publisher,
        bridge,
        TimerAction(period=3.0, actions=[OpaqueFunction(function=spawn)]),
        rviz_node,
    ])
