Saved maps (map coordinates = Gazebo coordinates).

house_map.yaml / .pgm is the map of house.world that navigation.launch.py uses by default.

Make a new one:
    ros2 launch chassis_description mapping.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard     # drive around
    ros2 run chassis_description save_map                    # or: save_map my_map
