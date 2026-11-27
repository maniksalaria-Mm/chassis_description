"""SLAM mapping: Gazebo + RViz open together, slam_toolbox builds the map as you drive.

    ros2 launch chassis_description mapping.launch.py
    # other terminal: drive around
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
    # when the map looks complete, save it (navigation uses it straight away):
    ros2 run chassis_description save_map

    ros2 launch chassis_description mapping.launch.py world:=house.world   # another world
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_path = get_package_share_directory('chassis_description')

    sim = GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_path, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'yaw': LaunchConfiguration('yaw'),
            'headless': LaunchConfiguration('headless'),
            'rviz': LaunchConfiguration('rviz'),
            'rviz_config': os.path.join(pkg_path, 'rviz', 'mapping.rviz'),
        }.items())])

    # slam_toolbox's own launch file handles the lifecycle (configure/activate) on Jazzy
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'),
                         'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': LaunchConfiguration('slam_params_file'),
            'use_sim_time': 'true',
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='college.world'),
        DeclareLaunchArgument('x', default_value='auto', description='auto = start point of the world'),
        DeclareLaunchArgument('y', default_value='auto'),
        DeclareLaunchArgument('yaw', default_value='auto'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = Gazebo without its window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg_path, 'config', 'mapper_params_online_async.yaml')),
        sim,
        # start SLAM once the robot is spawned and /scan + /tf are flowing
        TimerAction(period=6.0, actions=[slam]),
    ])
