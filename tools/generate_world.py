#!/usr/bin/env python3
"""
Generates worlds/farm_obstacles.world (Gazebo Harmonic, SDF 1.9).

A 20 x 16 m walled farmyard full of obstacles: a barn you can drive into,
crop rows, round hay bales, trees, a water tank, a tractor, crates, barrels,
rocks and a few wall sections.  It is closed on all sides, which gives the
lidar something to see in every direction and makes SLAM maps clean.

Everything is primitive shapes (no model downloads).  Edit and re-run:

    python3 tools/generate_world.py
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'worlds', 'farm_obstacles.world')

HALF_X, HALF_Y = 10.0, 8.0          # yard interior
WALL_T, WALL_H = 0.2, 1.2

COL = {
    'grass':  (0.30, 0.50, 0.20),
    'dirt':   (0.50, 0.36, 0.20),
    'fence':  (0.55, 0.38, 0.22),
    'post':   (0.40, 0.27, 0.15),
    'barn':   (0.62, 0.12, 0.10),
    'roof':   (0.30, 0.30, 0.32),
    'trim':   (0.92, 0.92, 0.88),
    'crop':   (0.10, 0.55, 0.08),
    'hay':    (0.85, 0.72, 0.35),
    'trunk':  (0.35, 0.22, 0.12),
    'leaf':   (0.12, 0.40, 0.12),
    'tank':   (0.65, 0.68, 0.72),
    'crate':  (0.70, 0.52, 0.30),
    'barrel': (0.15, 0.35, 0.65),
    'rock':   (0.45, 0.45, 0.43),
    'tractor': (0.10, 0.50, 0.15),
    'tyre':   (0.06, 0.06, 0.06),
    'concrete': (0.62, 0.62, 0.60),
}


def material(rgb):
    r, g, b = rgb
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular></material>')


class Link:
    def __init__(self):
        self.parts, self.n = [], 0

    def _add(self, pose, geom, rgb, collide):
        self.n += 1
        p = '<pose>{:.3f} {:.3f} {:.3f} {:.4f} {:.4f} {:.4f}</pose>'.format(*pose)
        self.parts.append(f'<visual name="v{self.n}">{p}{geom}{material(rgb)}</visual>')
        if collide:
            self.parts.append(f'<collision name="c{self.n}">{p}{geom}</collision>')

    def box(self, x, y, z, sx, sy, sz, rgb, collide=True, yaw=0.0):
        g = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
        self._add((x, y, z, 0, 0, yaw), g, rgb, collide)

    def cyl(self, x, y, z, r, h, rgb, collide=True, roll=0.0, pitch=0.0, yaw=0.0):
        g = (f'<geometry><cylinder><radius>{r:.3f}</radius>'
             f'<length>{h:.3f}</length></cylinder></geometry>')
        self._add((x, y, z, roll, pitch, yaw), g, rgb, collide)

    def sphere(self, x, y, z, r, rgb, collide=True):
        g = f'<geometry><sphere><radius>{r:.3f}</radius></sphere></geometry>'
        self._add((x, y, z, 0, 0, 0), g, rgb, collide)


def model(name, link, x=0.0, y=0.0, yaw=0.0):
    body = '\n        '.join(link.parts)
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>
      <link name="link">
        {body}
      </link>
    </model>'''


# ---------------------------------------------------------------- pieces
def ground():
    L = Link()
    L.box(0, 0, -0.05, 2 * HALF_X + 6, 2 * HALF_Y + 6, 0.1, COL['grass'])
    # dirt tracks (visual only)
    L.box(0, -1.0, 0.002, 2 * HALF_X - 1, 1.6, 0.004, COL['dirt'], collide=False)
    L.box(2.5, 1.5, 0.002, 1.6, 6.0, 0.004, COL['dirt'], collide=False)
    # concrete pad in front of the barn
    L.box(7.0, 2.2, 0.003, 3.6, 1.6, 0.006, COL['concrete'], collide=False)
    return model('ground', L)


def perimeter():
    L = Link()
    h = WALL_H
    L.box(0, HALF_Y + WALL_T / 2, h / 2, 2 * HALF_X + 2 * WALL_T, WALL_T, h, COL['fence'])
    L.box(0, -HALF_Y - WALL_T / 2, h / 2, 2 * HALF_X + 2 * WALL_T, WALL_T, h, COL['fence'])
    L.box(HALF_X + WALL_T / 2, 0, h / 2, WALL_T, 2 * HALF_Y, h, COL['fence'])
    L.box(-HALF_X - WALL_T / 2, 0, h / 2, WALL_T, 2 * HALF_Y, h, COL['fence'])
    # fence posts (visual detail)
    for x in range(-10, 11, 2):
        for y in (HALF_Y + WALL_T / 2, -HALF_Y - WALL_T / 2):
            L.box(x, y, 0.7, 0.16, 0.3, 1.4, COL['post'], collide=False)
    for y in range(-8, 9, 2):
        for x in (HALF_X + WALL_T / 2, -HALF_X - WALL_T / 2):
            L.box(x, y, 0.7, 0.3, 0.16, 1.4, COL['post'], collide=False)
    return model('yard_fence', L)


def barn():
    """Barn in the +x,+y corner with a 1.8 m doorway facing the yard (-y side)."""
    L = Link()
    x0, x1, y0, y1 = 4.6, 9.6, 3.0, 7.6
    t, h = 0.2, 3.0
    cx, w = (x0 + x1) / 2, x1 - x0
    door_c, door_w = 7.0, 1.8
    L.box(cx, y1, h / 2, w, t, h, COL['barn'])                              # back
    L.box(x0, (y0 + y1) / 2, h / 2, t, y1 - y0, h, COL['barn'])             # left
    L.box(x1, (y0 + y1) / 2, h / 2, t, y1 - y0, h, COL['barn'])             # right
    left_len = (door_c - door_w / 2) - x0
    right_len = x1 - (door_c + door_w / 2)
    L.box(x0 + left_len / 2, y0, h / 2, left_len, t, h, COL['barn'])        # front, left of door
    L.box(x1 - right_len / 2, y0, h / 2, right_len, t, h, COL['barn'])      # front, right of door
    L.box(door_c, y0, h - 0.4, door_w, t, 0.8, COL['barn'], collide=False)  # lintel above door
    # white trim around the doorway
    for dx in (-door_w / 2 - 0.06, door_w / 2 + 0.06):
        L.box(door_c + dx, y0 - 0.11, 1.3, 0.12, 0.02, 2.6, COL['trim'], collide=False)
    # pitched roof (visual only)
    for s in (-1, 1):
        L.box(cx, (y0 + y1) / 2 + s * 1.2, h + 0.65, w + 0.4, 2.7, 0.08, COL['roof'],
              collide=False)
    # stuff inside the barn
    L.box(5.4, 6.9, 0.4, 1.0, 0.8, 0.8, COL['crate'])
    L.box(5.4, 6.9, 1.1, 0.8, 0.7, 0.6, COL['crate'])
    L.cyl(8.6, 6.6, 0.6, 0.6, 1.0, COL['hay'], roll=math.pi / 2)
    L.cyl(8.6, 5.2, 0.6, 0.6, 1.0, COL['hay'], roll=math.pi / 2)
    L.box(6.2, 4.2, 0.45, 0.3, 1.6, 0.9, COL['fence'])                      # stall divider
    return model('barn', L)


def crop_rows():
    """Five crop rows (with collision) in the -x,+y corner, 0.75 m gaps."""
    L = Link()
    for i in range(5):
        y = 3.2 + i * 1.0
        L.box(-6.0, y, 0.3, 6.0, 0.25, 0.6, COL['crop'])
        for k in range(12):   # bushy tops
            L.sphere(-8.75 + k * 0.5, y, 0.6, 0.16, COL['crop'], collide=False)
    return model('crop_rows', L)


def hay_bales():
    L = Link()
    # round bales lying on their side
    for x, y, yaw in [(1.0, -5.6, 0.0), (2.3, -5.6, 0.0), (1.65, -4.6, 0.3), (-1.5, 4.8, 1.2)]:
        L.cyl(x, y, 0.6, 0.6, 1.1, COL['hay'], roll=math.pi / 2, yaw=yaw)
    # square bales
    for x, y in [(4.0, -6.8), (4.0, -6.0)]:
        L.box(x, y, 0.35, 1.0, 0.5, 0.7, COL['hay'])
    return model('hay_bales', L)


def trees():
    L = Link()
    for x, y, s in [(-8.5, -6.5, 1.0), (-6.0, -2.8, 0.85), (-8.6, 0.8, 0.9),
                    (0.5, 6.8, 0.9), (8.8, -2.5, 0.8)]:
        L.cyl(x, y, 1.0, 0.18 * s, 2.0, COL['trunk'])
        L.sphere(x, y, 2.3 * s + 0.4, 1.0 * s, COL['leaf'], collide=False)
    return model('trees', L)


def water_tank():
    L = Link()
    L.cyl(8.0, -5.8, 1.1, 1.0, 2.2, COL['tank'])
    L.cyl(8.0, -5.8, 2.25, 1.05, 0.1, COL['roof'], collide=False)
    return model('water_tank', L)


def tractor():
    L = Link()
    L.box(0, 0, 0.75, 1.8, 0.9, 0.7, COL['tractor'])           # body
    L.box(-0.45, 0, 1.55, 0.8, 0.85, 0.9, COL['tractor'])      # cab
    for x, y, r, w in [(-0.6, 0.62, 0.65, 0.4), (-0.6, -0.62, 0.65, 0.4),
                       (0.7, 0.55, 0.38, 0.25), (0.7, -0.55, 0.38, 0.25)]:
        L.cyl(x, y, r, r, w, COL['tyre'], roll=math.pi / 2)
    return model('tractor', L, x=-3.5, y=-6.2, yaw=0.35)


def clutter():
    L = Link()
    # crates
    for x, y, s in [(3.6, 3.6, 0.6), (3.6, 4.3, 0.6), (-3.0, 2.2, 0.7), (6.0, -2.3, 0.6),
                    (-9.2, -4.0, 0.7), (-9.2, -3.2, 0.7)]:
        L.box(x, y, s / 2, s, s, s, COL['crate'])
    # barrels
    for x, y in [(5.2, -4.6), (5.8, -4.6), (5.5, -5.1), (-1.0, 2.6), (9.3, 1.0), (9.3, 0.3)]:
        L.cyl(x, y, 0.45, 0.3, 0.9, COL['barrel'])
    # rocks (low, but taller than the lidar at 0.17 m)
    for x, y, r in [(-4.6, 0.6, 0.35), (2.8, -2.9, 0.3), (-7.0, -5.0, 0.4), (6.5, 0.4, 0.3)]:
        L.sphere(x, y, r * 0.8, r, COL['rock'])
    return model('clutter', L)


def inner_walls():
    """A few wall sections that make loops and corridors."""
    L = Link()
    h, t = 1.0, 0.2
    L.box(-2.0, 1.4, h / 2, 3.0, t, h, COL['concrete'])       # straight wall
    L.box(-0.6, 0.6, h / 2, t, 1.6, h, COL['concrete'])       # L return (east end)
    L.box(4.0, -3.2, h / 2, t, 2.4, h, COL['concrete'])       # short wall near the bales
    L.box(-6.5, 1.6, h / 2, 2.4, t, h, COL['fence'])    # pen fence
    L.box(-7.7, 0.8, h / 2, t, 1.8, h, COL['fence'])
    return model('inner_walls', L)


# ---------------------------------------------------------------- world
def world():
    models = ''.join([ground(), perimeter(), barn(), crop_rows(), hay_bales(), trees(),
                      water_tank(), tractor(), clutter(), inner_walls()])
    return f'''<?xml version="1.0"?>
<!-- AUTO-GENERATED by tools/generate_world.py - edit that script, not this file -->
<sdf version="1.9">
  <world name="farm_obstacles">

    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <gravity>0 0 -9.81</gravity>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.62 0.78 0.92 1</background>
      <shadows>true</shadows>
    </scene>

    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.9 0.9 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -1</direction>
    </light>
{models}
  </world>
</sdf>
'''


if __name__ == '__main__':
    with open(OUT, 'w') as f:
        f.write(world())
    print('wrote', os.path.relpath(OUT))
