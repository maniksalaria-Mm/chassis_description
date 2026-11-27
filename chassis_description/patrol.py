#!/usr/bin/env python3
"""Automatic tour of the world with Nav2 (college floor: lobby, corridors, stair hall ...).

    ros2 run chassis_description patrol            # with navigation.launch.py running
    ros2 run chassis_description patrol --loop     # keep patrolling until Ctrl+C
    ros2 run chassis_description patrol --world house   # force the tour of another world

The tour is picked from the world Gazebo is running (see world_info.py).

Goal coordinates are in the MAP frame, which is the same as Gazebo's world
frame (the robot's odometry comes straight from Gazebo), so you can read the
coordinates of any spot off the Gazebo window.
"""
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from chassis_description.world_info import DEFAULT_WORLD, running_world, tour, world_key

MAP_OFFSET_X, MAP_OFFSET_Y = 0.0, 0.0   # map frame = Gazebo world frame


def make_pose(nav, x_world, y_world, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x_world + MAP_OFFSET_X
    p.pose.position.y = y_world + MAP_OFFSET_Y
    yaw = math.radians(yaw_deg)
    p.pose.orientation.z = math.sin(yaw / 2)
    p.pose.orientation.w = math.cos(yaw / 2)
    return p


def pick_world():
    if '--world' in sys.argv:
        i = sys.argv.index('--world')
        if i + 1 < len(sys.argv):
            return world_key(sys.argv[i + 1])
    return running_world() or world_key(DEFAULT_WORLD)


def main():
    loop = '--loop' in sys.argv
    world = pick_world()
    rooms = tour(world)
    if not rooms:
        print(f'No tour defined for world "{world}" (add one in world_info.py).')
        return
    rclpy.init()
    nav = BasicNavigator()
    # Only wait for the navigation servers. Waiting for 'amcl' would make the
    # helper publish a (0, 0) initial pose and throw AMCL 6 m off; the launch
    # file already starts AMCL at the spawn point of the world.
    nav.waitUntilNav2Active(localizer='robot_localization')
    nav.get_logger().info(f'Tour of the {world} world: {len(rooms)} stops')

    try:
        while True:
            for name, x, y, yaw in rooms:
                nav.get_logger().info(f'Going to the {name} ...')
                nav.goToPose(make_pose(nav, x, y, yaw))
                while not nav.isTaskComplete():
                    fb = nav.getFeedback()
                    if fb is not None:
                        print(f'\r  {fb.distance_remaining:5.2f} m to go   ', end='', flush=True)
                print()
                result = nav.getResult()
                if result == TaskResult.SUCCEEDED:
                    nav.get_logger().info(f'Reached the {name}')
                else:
                    nav.get_logger().warn(f'Could not reach the {name} ({result}), skipping')
            if not loop:
                break
    except KeyboardInterrupt:
        nav.cancelTask()
    nav.get_logger().info('Patrol finished')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
