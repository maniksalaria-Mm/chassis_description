#!/usr/bin/env python3
"""
Generates worlds/house.world (Gazebo Harmonic, SDF 1.9): an indoor house/office.

    16 x 12 m floor, 2.5 m walls, a 1.6 m wide corridor through the middle
    Top row:    living room | kitchen (open plan to living room) | bedroom
    Bottom row: office | meeting room | bathroom | storage room
    Doorways are 1.2 - 1.4 m wide (the robot is 0.5 m wide and needs a
    0.84 m circle to turn on the spot).

Furniture has real collision.  The lidar scans 0.17 m above the floor, so
table and chair legs show up as small dots in the map, the same as on a
real robot.

Edit and re-run:   python3 tools/generate_house_world.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from generate_world import Link, model  # noqa: E402  (shared helpers)

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'worlds', 'house.world')

X0, X1, Y0, Y1 = -8.0, 8.0, -6.0, 6.0
CY = 0.8                     # corridor walls at y = +/-0.8
T, H = 0.15, 2.5             # wall thickness / height
DOOR_H = 2.15                # doorway height

C = {
    'wall': (0.90, 0.88, 0.82), 'outer': (0.80, 0.78, 0.72), 'frame': (0.45, 0.32, 0.20),
    'wood': (0.55, 0.38, 0.22), 'dark': (0.20, 0.20, 0.22), 'white': (0.95, 0.95, 0.95),
    'sofa': (0.25, 0.35, 0.55), 'bed': (0.75, 0.75, 0.82), 'blanket': (0.55, 0.20, 0.25),
    'counter': (0.85, 0.85, 0.83), 'steel': (0.70, 0.72, 0.75), 'chair': (0.15, 0.15, 0.17),
    'pot': (0.60, 0.35, 0.20), 'leaf': (0.15, 0.45, 0.15), 'box': (0.70, 0.52, 0.30),
    'green': (0.20, 0.45, 0.30),
    'f_corridor': (0.62, 0.60, 0.56), 'f_wood': (0.62, 0.45, 0.28), 'f_tile': (0.80, 0.82, 0.84),
    'f_carpet': (0.40, 0.42, 0.50), 'f_grey': (0.55, 0.57, 0.58), 'rug': (0.60, 0.25, 0.20),
}

# ------------------------------------------------------------------ walls
def hwall(L, y, x0, x1, gaps=(), col='wall'):
    """Wall along x at height y, from x0 to x1, with door gaps [(centre, width)]."""
    cuts = sorted((c - w / 2, c + w / 2) for c, w in gaps)
    a = x0
    for g0, g1 in cuts + [(x1, x1)]:
        if g0 - a > 1e-3:
            L.box((a + g0) / 2, y, H / 2, g0 - a, T, H, C[col])
        a = g1
    for c, w in gaps:
        # wall above the doorway (door height 2.15 m)
        L.box(c, y, (DOOR_H + H) / 2, w, T, H - DOOR_H, C[col])
        # door frame trim (visual). Sits 5 mm inside the opening so its faces
        # never coincide with the wall ends (avoids flickering stripes).
        for s in (-1, 1):
            L.box(c + s * (w / 2 + 0.025), y, 1.05, 0.06, T + 0.04, 2.1, C['frame'], collide=False)
        L.box(c, y, DOOR_H - 0.03, w + 0.11, T + 0.04, 0.06, C['frame'], collide=False)


def vwall(L, x, y0, y1, gaps=(), col='wall'):
    cuts = sorted((c - w / 2, c + w / 2) for c, w in gaps)
    a = y0
    for g0, g1 in cuts + [(y1, y1)]:
        if g0 - a > 1e-3:
            L.box(x, (a + g0) / 2, H / 2, T, g0 - a, H, C[col])
        a = g1


def structure():
    L = Link()
    # floors (visual), one colour per room
    L.box(0, 0, -0.05, X1 - X0 + 2, Y1 - Y0 + 2, 0.1, C['f_grey'])
    for (x0, x1, y0, y1, col) in [
            (X0, X1, -CY, CY, 'f_corridor'),
            (-8, 3.5, CY, 6, 'f_wood'),            # living + kitchen
            (3.5, 8, CY, 6, 'f_carpet'),            # bedroom
            (-8, 2, -6, -CY, 'f_grey'),             # office + meeting
            (2, 4.5, -6, -CY, 'f_tile'),            # bathroom
            (4.5, 8, -6, -CY, 'f_grey')]:           # storage
        L.box((x0 + x1) / 2, (y0 + y1) / 2, 0.002, x1 - x0, y1 - y0, 0.004, C[col], collide=False)
    L.box(1.6, 3.6, 0.0055, 3.8, 4.4, 0.003, C['f_tile'], collide=False)  # kitchen tiles (above the wood floor)
    L.box(-5.2, 3.8, 0.005, 3.0, 2.0, 0.004, C['rug'], collide=False)     # living-room rug

    # outer shell
    hwall(L, Y1 + T / 2, X0 - T, X1 + T, col='outer')
    hwall(L, Y0 - T / 2, X0 - T, X1 + T, col='outer')
    vwall(L, X1 + T / 2, Y0, Y1, col='outer')
    vwall(L, X0 - T / 2, Y0, Y1, col='outer')

    # corridor walls with doors
    hwall(L, CY, X0, X1, gaps=[(-4.5, 1.4), (1.0, 1.2), (5.5, 1.2)])
    hwall(L, -CY, X0, X1, gaps=[(-5.5, 1.2), (-0.5, 1.2), (3.2, 1.2), (6.3, 1.2)])

    # room partitions
    vwall(L, -1.0, CY, Y1, gaps=[(3.6, 2.2)])       # living <-> kitchen: wide opening
    vwall(L, 3.5, CY, Y1)                           # kitchen | bedroom
    vwall(L, -3.0, Y0, -CY)                         # office | meeting
    vwall(L, 2.0, Y0, -CY)                          # meeting | bathroom
    vwall(L, 4.5, Y0, -CY)                          # bathroom | storage
    return model('house_structure', L)


# -------------------------------------------------------------- furniture
def table(L, x, y, sx, sy, h=0.75, col='wood', leg=0.05):
    L.box(x, y, h - 0.02, sx, sy, 0.04, C[col])
    for dx in (-1, 1):
        for dy in (-1, 1):
            L.box(x + dx * (sx / 2 - leg), y + dy * (sy / 2 - leg), (h - 0.04) / 2,
                  leg, leg, h - 0.04, C[col])


def pedestal_table(L, x, y, sx, sy, posts_x=(0.0,), h=0.75, col='wood'):
    """Table on central pedestal column(s): no cage of legs for the robot to get
    trapped in. The foot plate is visual only (too low for the lidar to see)."""
    L.box(x, y, h - 0.02, sx, sy, 0.04, C[col])
    for px in posts_x:
        L.cyl(x + px, y, (h - 0.04) / 2, 0.07, h - 0.04, C[col])
        L.cyl(x + px, y, 0.015, 0.30, 0.03, C[col], collide=False)


def panel_desk(L, x, y, sx, sy, h=0.75, col='wood'):
    """Office desk with solid side panels (seen by the lidar as two short walls)."""
    L.box(x, y, h - 0.02, sx, sy, 0.04, C[col])
    for s_ in (-1, 1):
        L.box(x + s_ * (sx / 2 - 0.02), y, (h - 0.04) / 2, 0.04, sy, h - 0.04, C[col])


def chair(L, x, y, facing_y=1):
    """Dining chair: 4 legs, seat, backrest on the side away from the table."""
    s = 0.42
    L.box(x, y, 0.45, s, s, 0.04, C['wood'])
    for dx in (-1, 1):
        for dy in (-1, 1):
            L.box(x + dx * (s / 2 - 0.03), y + dy * (s / 2 - 0.03), 0.22, 0.03, 0.03, 0.44, C['wood'])
    L.box(x, y - facing_y * (s / 2 - 0.02), 0.72, s, 0.04, 0.5, C['wood'])


def office_chair(L, x, y):
    L.cyl(x, y, 0.03, 0.30, 0.06, C['chair'], collide=False)  # star base: below the lidar, so not solid
    L.cyl(x, y, 0.25, 0.03, 0.40, C['steel'])          # gas lift
    L.box(x, y, 0.48, 0.48, 0.48, 0.07, C['chair'])     # seat
    L.box(x, y + 0.22, 0.80, 0.46, 0.05, 0.55, C['chair'], collide=False)


def plant(L, x, y, s=1.0):
    L.cyl(x, y, 0.2 * s, 0.18 * s, 0.4 * s, C['pot'])
    L.sphere(x, y, 0.65 * s, 0.32 * s, C['leaf'], collide=False)


def living_room(L):
    L.box(-5.4, 5.45, 0.42, 2.6, 0.85, 0.84, C['sofa'])          # main sofa
    L.box(-5.4, 5.80, 0.75, 2.6, 0.2, 0.5, C['sofa'], collide=False)
    L.box(-7.45, 3.9, 0.42, 0.85, 1.8, 0.84, C['sofa'])          # side sofa
    table(L, -5.2, 3.9, 1.2, 0.6, h=0.42)                        # coffee table
    L.box(-6.9, 1.12, 0.25, 1.6, 0.4, 0.5, C['dark'])            # TV stand
    L.box(-6.9, 1.12, 0.95, 1.4, 0.06, 0.8, C['dark'], collide=False)  # TV
    L.box(-3.0, 4.6, 0.42, 0.85, 0.85, 0.84, C['sofa'])          # armchair
    L.box(-2.3, 5.78, 0.9, 1.4, 0.35, 1.8, C['wood'])            # bookshelf
    plant(L, -1.45, 1.3)
    plant(L, -7.6, 5.6)


def kitchen(L):
    L.box(1.6, 5.68, 0.45, 3.4, 0.6, 0.9, C['counter'])         # back counter
    L.box(3.12, 4.1, 0.45, 0.6, 2.6, 0.9, C['counter'])         # side counter
    L.box(-0.55, 5.6, 0.9, 0.75, 0.7, 1.8, C['steel'])          # fridge
    L.box(1.6, 5.68, 0.91, 0.6, 0.5, 0.02, C['dark'], collide=False)   # hob
    pedestal_table(L, 1.0, 3.0, 1.4, 0.9)                        # dining table (pedestal)
    for x in (0.6, 1.4):
        chair(L, x, 3.75, facing_y=-1)
        chair(L, x, 2.25, facing_y=1)


def bedroom(L):
    L.box(6.6, 4.6, 0.275, 1.6, 2.0, 0.55, C['bed'])
    L.box(6.6, 4.3, 0.56, 1.62, 1.3, 0.04, C['blanket'], collide=False)
    L.box(6.6, 5.65, 0.6, 1.7, 0.08, 1.2, C['wood'])            # headboard
    for x in (5.45, 7.75):
        L.box(x, 5.5, 0.27, 0.4, 0.4, 0.54, C['wood'])           # nightstands
    L.box(4.0, 4.0, 1.0, 0.6, 1.8, 2.0, C['wood'])               # wardrobe
    table(L, 7.4, 1.6, 1.0, 0.5)                                 # desk
    chair(L, 7.4, 2.15, facing_y=-1)
    plant(L, 3.9, 1.3, 0.8)


def office(L):
    for x in (-6.8, -4.4):
        for y in (-3.0, -5.0):
            panel_desk(L, x, y, 1.4, 0.7)
            L.box(x, y - 0.2, 0.95, 0.55, 0.04, 0.35, C['dark'], collide=False)   # monitor
            office_chair(L, x, y + 0.65)
    for y in (-1.6, -2.25):
        L.box(-7.75, y, 0.65, 0.45, 0.6, 1.3, C['steel'])         # filing cabinets
    L.box(-3.45, -5.6, 0.5, 0.5, 0.5, 1.0, C['white'])           # printer
    plant(L, -3.45, -1.3)


def meeting_room(L):
    pedestal_table(L, -0.5, -3.6, 2.4, 1.1, posts_x=(-0.7, 0.7))  # meeting table (2 pedestals)
    for x in (-1.3, -0.5, 0.3):
        chair(L, x, -2.75, facing_y=-1)
        chair(L, x, -4.45, facing_y=1)
    L.box(-0.5, -5.9, 1.4, 2.0, 0.05, 1.1, C['white'], collide=False)   # whiteboard
    plant(L, 1.55, -5.55)


def bathroom(L):
    L.box(3.25, -5.35, 0.3, 1.7, 0.8, 0.6, C['white'])           # bathtub
    L.box(4.15, -2.0, 0.38, 0.4, 0.6, 0.75, C['white'])          # toilet
    L.box(2.3, -2.3, 0.43, 0.45, 0.6, 0.85, C['white'])          # sink unit


def storage(L):
    L.box(7.7, -3.4, 1.0, 0.5, 3.0, 2.0, C['steel'])             # shelving
    L.box(5.6, -5.7, 1.0, 2.0, 0.5, 2.0, C['steel'])
    for x, y, s, z in [(5.0, -2.2, 0.6, 0.3), (5.0, -2.9, 0.6, 0.3), (5.0, -2.9, 0.5, 0.85),
                       (6.3, -4.1, 0.5, 0.25), (7.2, -1.2, 0.5, 0.25)]:
        L.box(x, y, z, s, s, s if z < 0.5 else 0.5, C['box'])


def corridor(L):
    plant(L, 7.6, 0.0, 0.9)
    L.box(3.0, 0.6, 0.45, 1.2, 0.3, 0.9, C['wood'])               # console table by the wall


def furniture():
    out = []
    for name, fn in [('living_room', living_room), ('kitchen', kitchen), ('bedroom', bedroom),
                     ('office', office), ('meeting_room', meeting_room), ('bathroom', bathroom),
                     ('storage', storage), ('corridor', corridor)]:
        L = Link()
        fn(L)
        out.append(model(name + '_furniture', L))
    return ''.join(out)


def lights():
    out = []
    for i, (x, y) in enumerate([(-4.5, 3.4), (1.2, 3.4), (5.7, 3.4), (-5.5, -3.4), (-0.5, -3.4),
                                (3.2, -3.4), (6.2, -3.4), (-4.0, 0.0), (3.0, 0.0)]):
        out.append(f'''
    <light type="point" name="ceiling_light_{i}">
      <pose>{x} {y} 2.3 0 0 0</pose>
      <diffuse>0.45 0.43 0.40 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>8</range><constant>0.4</constant><linear>0.08</linear><quadratic>0.02</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>''')
    return ''.join(out)


def world():
    return f'''<?xml version="1.0"?>
<!-- AUTO-GENERATED by tools/generate_house_world.py - edit that script, not this file -->
<sdf version="1.9">
  <world name="house">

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
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.70 0.78 0.85 1</background>
      <shadows>false</shadows>
    </scene>


    <light name="sun" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.7 0.7 0.68 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 0.2 -1</direction>
    </light>
{lights()}
{structure()}
{furniture()}
  </world>
</sdf>
'''


if __name__ == '__main__':
    with open(OUT, 'w') as f:
        f.write(world())
    print('wrote', os.path.relpath(OUT))
