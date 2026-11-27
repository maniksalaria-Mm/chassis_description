"""Per-world settings shared by the launch files, patrol and save_map.

Coordinates are Gazebo world coordinates, which are also the map coordinates
(the robot's odometry comes straight from Gazebo).
"""
import os
import re
import subprocess

DEFAULT_WORLD = 'college.world'

WORLDS = {
    # 2nd floor of the Mechatronics department (built from the reference pictures)
    'college': {
        'spawn': (2.0, 0.0, 0.0),
        # (name, x, y, heading in degrees)
        'tour': [
            ('Department of Mechatronics sign', 22.0, 0.0, 0),
            ('stair hall', 27.1, 0.0, 0),
            ('Faculty Room 217', 3.4, -0.55, -90),
            ('lift (lobby)', -7.0, 1.6, 180),
            ("Tinkerers' Lab", -5.75, 15.5, 90),
            ('water cooler', -5.9, -6.6, -90),
            ('end of the water-cooler corridor', -5.75, -14.6, -90),
            ('NB-208 Robotics & Mechatronics Research Lab', 1.0, 0.55, 90),
            ('start', 2.0, 0.0, 0),
        ],
    },
    'house': {
        'spawn': (-6.0, 0.0, 0.0),
        'tour': [
            ('living room', -4.5, 2.9, 90),
            ('kitchen', 2.4, 1.7, 90),
            ('bedroom', 5.0, 2.5, 0),
            ('storage room', 6.0, -2.0, -90),
            ('meeting room', 1.2, -2.0, -90),
            ('office', -5.6, -1.6, -90),
            ('start', -6.0, 0.0, 0),
        ],
    },
    'farm_obstacles': {'spawn': (0.0, 0.0, 0.0), 'tour': []},
    'farm': {'spawn': (0.0, 0.0, 0.0), 'tour': []},
}


def world_key(world):
    """'college.world' / '/path/college.world' / 'college' -> 'college'"""
    name = os.path.basename(str(world))
    for ext in ('.world', '.sdf'):
        if name.endswith(ext):
            name = name[:-len(ext)]
    return name


def spawn_pose(world):
    return WORLDS.get(world_key(world), {}).get('spawn', (0.0, 0.0, 0.0))


def tour(world):
    return WORLDS.get(world_key(world), {}).get('tour', [])


def map_name(world):
    return world_key(world) + '_map'


def running_world(timeout=5.0):
    """Name of the world Gazebo is running right now (None if Gazebo isn't running)."""
    try:
        out = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True,
                             timeout=timeout).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    names = re.findall(r'^/world/([^/\s]+)/', out, flags=re.M)
    return max(set(names), key=names.count) if names else None
