#!/usr/bin/env python3
"""
Generates worlds/college.world (Gazebo Harmonic, SDF 1.9) - the 2nd floor of the
college's Mechatronics department, rebuilt from the reference pictures - plus
its sign textures (textures/college/*.png) and a ready-made navigation map
(maps/college_map.yaml / .pgm).

Floor plan (metres, world frame = map frame, x to the right / y up):

                     Tinkerers' Lab corridor  (x -7..-4.5, y 4.5..18)
                              |
   lift / fire exit -- LOBBY (x -9..0, y -4.5..4.5) -- MAIN CORRIDOR (x 0..26, y -1.5..1.5) -- STAIR HALL
                              |                                                           (x 26..33, y -4..4)
                     Water-cooler corridor   (x -7..-4.5, y -16..-4.5)

  * The robot starts at the lobby end of the main corridor (2, 0) looking down it
    (picture 19: bench on the left, Faculty Room 217 and the display cabinets on the right).
  * Room doors are closed (only the corridors are open), the lift doors are closed,
    and the stairs are behind a barrier / parapet so the robot cannot drive onto them.
  * Everything the robot could hit is solid down to the floor, so the lidar
    (0.17 m above the floor) sees it.  Ceiling beams, fans, lights and signs
    are visual only.

Edit and re-run:   python3 tools/generate_college_world.py
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import college_textures  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
OUT = os.path.join(PKG, 'worlds', 'college.world')
MAP_OUT = os.path.join(PKG, 'maps', 'college_map')
TEX = 'model://chassis_description/textures/college/'

T, H = 0.2, 3.0          # wall thickness / height
DADO = 1.0               # beige lower band of the walls

C = {
    'wall': (0.95, 0.95, 0.93), 'dado': (0.84, 0.76, 0.62), 'trim': (0.93, 0.88, 0.76),
    'beam': (0.62, 0.62, 0.64), 'door': (0.82, 0.72, 0.58), 'frame': (0.74, 0.63, 0.48),
    'lilac': (0.86, 0.80, 0.86), 'dark': (0.24, 0.25, 0.28), 'red': (0.85, 0.18, 0.18),
    'handle': (0.12, 0.12, 0.12), 'glass': (0.70, 0.80, 0.86), 'win': (0.55, 0.60, 0.66),
    'cab': (0.96, 0.96, 0.95), 'cab_back': (1.0, 0.80, 0.32), 'shelf_unit': (0.72, 0.70, 0.80),
    'bench': (0.80, 0.80, 0.80), 'pot': (0.55, 0.36, 0.22), 'leaf': (0.30, 0.62, 0.30),
    'steel': (0.78, 0.80, 0.82), 'steel_d': (0.55, 0.57, 0.60), 'mat': (0.42, 0.42, 0.43),
    'step': (0.30, 0.30, 0.32), 'pillar': (0.80, 0.22, 0.22), 'sky': (0.80, 0.92, 1.0),
    'cooler': (0.30, 0.29, 0.30), 'table': (0.10, 0.10, 0.10), 'light': (1.0, 1.0, 0.97),
    'fan': (0.92, 0.92, 0.92), 'rail': (0.75, 0.77, 0.80),
}

# walkable areas: (x0, x1, y0, y1)
LOBBY = (-9.0, 0.0, -4.5, 4.5)
MAIN = (0.0, 26.0, -1.5, 1.5)
HALL = (26.0, 28.4, -4.0, 4.0)          # stair hall floor in front of the stairs
TINK = (-7.0, -4.5, 4.5, 18.0)
WATER = (-7.0, -4.5, -16.0, -4.5)
STAIR_X0, STAIR_X1 = 28.6, 33.0         # both flights, behind barrier/parapet at x 28.4..28.6

# everything solid between these heights goes into the navigation map
MAP_Z0, MAP_Z1 = 0.05, 0.40
COLLISIONS = []                          # (kind, params) recorded for the map


# --------------------------------------------------------------------- SDF helpers
def material(rgb, emissive=0.0):
    r, g, b = rgb
    e = f'<emissive>{r * emissive:.3f} {g * emissive:.3f} {b * emissive:.3f} 1</emissive>' if emissive else ''
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular>{e}</material>')


def tex_material(name):
    """Textured material. Signs light themselves (emissive map) so they read like the
    pictures; floors are lit normally."""
    uri = TEX + name + '.png'
    glow = '' if name.startswith('floor') else f'<emissive_map>{uri}</emissive_map>'
    return ('<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
            '<specular>0.02 0.02 0.02 1</specular><pbr><metal>'
            f'<albedo_map>{uri}</albedo_map>{glow}'
            '<metalness>0.0</metalness><roughness>0.9</roughness></metal></pbr></material>')


class Link:
    def __init__(self):
        self.parts, self.n = [], 0

    def _pose(self, x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
        return f'<pose>{x:.3f} {y:.3f} {z:.3f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>'

    def _add(self, pose, geom, mat, collide, extra=''):
        self.n += 1
        if mat is not None:
            self.parts.append(f'<visual name="v{self.n}">{pose}{geom}{mat}{extra}</visual>')
        if collide:
            self.parts.append(f'<collision name="c{self.n}">{pose}{geom}</collision>')

    def box(self, x, y, z, sx, sy, sz, rgb, collide=True, yaw=0.0, glow=0.0, tex=None,
            alpha=None, visual=True):
        g = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
        mat = None
        if visual:
            mat = tex_material(tex) if tex else material(rgb, glow)
        extra = f'<transparency>{alpha}</transparency><cast_shadows>false</cast_shadows>' if alpha else ''
        self._add(self._pose(x, y, z, yaw=yaw), g, mat, collide, extra)
        if collide:
            COLLISIONS.append(('box', (x, y, z, sx, sy, sz, yaw)))

    def cyl(self, x, y, z, r, h, rgb, collide=True, roll=0.0, pitch=0.0, yaw=0.0, glow=0.0):
        g = (f'<geometry><cylinder><radius>{r:.3f}</radius>'
             f'<length>{h:.3f}</length></cylinder></geometry>')
        self._add(self._pose(x, y, z, roll, pitch, yaw), g, material(rgb, glow), collide)
        if collide and roll == 0 and pitch == 0:
            COLLISIONS.append(('cyl', (x, y, z, r, h)))

    def sphere(self, x, y, z, r, rgb, collide=False):
        g = f'<geometry><sphere><radius>{r:.3f}</radius></sphere></geometry>'
        self._add(self._pose(x, y, z), g, material(rgb), collide)


def model(name, link):
    body = '\n        '.join(link.parts)
    return f'''
    <model name="{name}">
      <static>true</static>
      <link name="link">
        {body}
      </link>
    </model>'''


# --------------------------------------------------------------------- walls
def wall_x(L, y_face, out, x0, x1, gaps=()):
    """Wall running along x. Its room-side face is at y=y_face, it is thick towards `out` (+1/-1).
    gaps = [(x_from, x_to)] are open passages (with a header above 2.5 m)."""
    yc = y_face + out * T / 2
    a = x0
    for g0, g1 in sorted(gaps) + [(x1, x1)]:
        if g0 - a > 1e-3:
            _wall_piece(L, (a + g0) / 2, yc, g0 - a, 'x')
        a = g1
    for g0, g1 in gaps:
        L.box((g0 + g1) / 2, yc, 2.75, g1 - g0, T, 0.5, C['wall'])


def wall_y(L, x_face, out, y0, y1, gaps=()):
    xc = x_face + out * T / 2
    a = y0
    for g0, g1 in sorted(gaps) + [(y1, y1)]:
        if g0 - a > 1e-3:
            _wall_piece(L, xc, (a + g0) / 2, g0 - a, 'y')
        a = g1
    for g0, g1 in gaps:
        L.box(xc, (g0 + g1) / 2, 2.75, T, g1 - g0, 0.5, C['wall'])


def _wall_piece(L, cx, cy, length, axis):
    if axis == 'x':
        L.box(cx, cy, H / 2, length, T, H, C['wall'])
        L.box(cx, cy, DADO / 2, length - 0.004, T + 0.02, DADO, C['dado'], collide=False)
        L.box(cx, cy, DADO + 0.015, length - 0.006, T + 0.03, 0.03, C['trim'], collide=False)
    else:
        L.box(cx, cy, H / 2, T, length, H, C['wall'])
        L.box(cx, cy, DADO / 2, T + 0.02, length - 0.004, DADO, C['dado'], collide=False)
        L.box(cx, cy, DADO + 0.015, T + 0.03, length - 0.006, 0.03, C['trim'], collide=False)


# A wall face: (axis, coordinate, normal).  axis 'y' = face is the plane y=coord,
# normal = +1/-1 is the direction from the wall into the corridor.
def on_wall(L, face, s, z, w, h, d, rgb=None, off=0.0, tex=None, collide=False, glow=0.0,
            alpha=None, visual=True):
    """Box mounted on a wall face: centred at `s` along the wall, height z (centre),
    w wide, h tall, d deep, its back `off` metres in front of the face."""
    axis, f, n = face
    c = f + n * (off + d / 2)
    if axis == 'y':
        L.box(s, c, z, w, d, h, rgb, collide, 0.0, glow, tex, alpha, visual)
    else:
        L.box(c, s, z, w, d, h, rgb, collide, math.pi / 2, glow, tex, alpha, visual)


def door(L, face, s, style='dark', plate=None, plate_side=1, w=1.0):
    on_wall(L, face, s, 1.10, w + 0.16, 2.20, 0.03, C['frame'])
    col = C['lilac'] if style == 'lilac' else C['door']
    on_wall(L, face, s, 1.05, w, 2.10, 0.02, col, off=0.03)
    hx = s + w / 2 - 0.12
    if style == 'dark':        # dark glass panel with a red square (pictures 04, 06, 07)
        on_wall(L, face, s, 1.45, 0.42, 0.75, 0.01, C['dark'], off=0.05)
        on_wall(L, face, s, 1.60, 0.10, 0.10, 0.005, C['red'], off=0.06)
    elif style in ('wood', 'lilac'):   # vision window (Faculty Room 217 / NB-208)
        on_wall(L, face, s + 0.12, 1.55, 0.38, 0.60, 0.01, C['glass'], off=0.05)
    on_wall(L, face, hx, 1.00, 0.05, 0.22, 0.04, C['handle'], off=0.05)
    on_wall(L, face, hx - 0.04, 1.08, 0.12, 0.03, 0.06, C['handle'], off=0.05)
    if plate:
        on_wall(L, face, s + plate_side * (w / 2 + 0.38), 1.65, 0.36, 0.30, 0.015, tex=plate, off=0.002)


def window(L, face, s, w=1.6, z0=1.15, z1=2.30):
    zc, h = (z0 + z1) / 2, z1 - z0
    on_wall(L, face, s, zc, w + 0.12, h + 0.12, 0.03, C['trim'])
    for k in (-1, 1):
        on_wall(L, face, s + k * (w / 4), zc, w / 2 - 0.08, h - 0.08, 0.01, C['win'], off=0.03)


def plant(L, x, y, s=1.0):
    L.cyl(x, y, 0.19 * s, 0.17 * s, 0.38 * s, C['pot'])
    L.sphere(x, y, 0.60 * s, 0.27 * s, C['leaf'])
    L.sphere(x + 0.10 * s, y + 0.06 * s, 0.75 * s, 0.17 * s, C['leaf'])


def hanging_sign(L, x, y, z, w, h, tex, across='y'):
    """Sign hanging from the ceiling, readable from both sides. across='y': it spans y."""
    yaw = math.pi / 2 if across == 'y' else 0.0
    L.box(x, y, z, w, 0.04, h, None, collide=False, yaw=yaw, tex=tex)
    for k in (-1, 1):
        dx, dy = (0, k * w * 0.35) if across == 'y' else (k * w * 0.35, 0)
        L.box(x + dx, y + dy, (z + h / 2 + H) / 2, 0.02, 0.02, H - z - h / 2, C['steel_d'], collide=False)


def fan(L, x, y):
    L.cyl(x, y, 2.86, 0.015, 0.28, C['fan'], collide=False)
    L.cyl(x, y, 2.70, 0.09, 0.08, C['fan'], collide=False)
    for k in range(3):
        a = k * 2 * math.pi / 3
        L.box(x + 0.42 * math.cos(a), y + 0.42 * math.sin(a), 2.70, 0.70, 0.11, 0.012,
              C['fan'], collide=False, yaw=a)


def ceiling_corridor(L, area, along='x', beam_every=3.5, fans=(), lights=()):
    """Grey beams + soffits along the walls + tube lights + fans (all visual)."""
    x0, x1, y0, y1 = area
    if along == 'x':
        for yy in (y0 + 0.2, y1 - 0.2):
            L.box((x0 + x1) / 2, yy, 2.88, x1 - x0, 0.4, 0.24, C['beam'], collide=False)
        x = x0 + beam_every
        while x < x1 - 0.5:
            L.box(x, (y0 + y1) / 2, 2.85, 0.3, y1 - y0 - 0.8, 0.3, C['beam'], collide=False)
            x += beam_every
        for lx in lights:
            L.box(lx, (y0 + y1) / 2, 2.96, 1.2, 0.18, 0.04, C['light'], collide=False, glow=1.0)
    else:
        for xx in (x0 + 0.2, x1 - 0.2):
            L.box(xx, (y0 + y1) / 2, 2.88, 0.4, y1 - y0, 0.24, C['beam'], collide=False)
        y = y0 + beam_every
        while y < y1 - 0.5:
            L.box((x0 + x1) / 2, y, 2.85, x1 - x0 - 0.8, 0.3, 0.3, C['beam'], collide=False)
            y += beam_every
        for ly in lights:
            L.box((x0 + x1) / 2, ly, 2.96, 0.18, 1.2, 0.04, C['light'], collide=False, glow=1.0)
    for fx, fy in fans:
        fan(L, fx, fy)


# --------------------------------------------------------------------- furniture
def cabinet(L, face, s0, s1, height, depth=0.45, shelves=4, seed=0):
    """Glass display cabinet with lit yellow back and items on the shelves (pictures 01-04)."""
    w, sm = s1 - s0, (s0 + s1) / 2
    on_wall(L, face, sm, height / 2, w, height, depth, None, collide=True, visual=False)
    on_wall(L, face, sm, height / 2, w - 0.06, height - 0.06, 0.02, C['cab_back'], off=0.012, glow=0.7)
    for k in (-1, 1):
        on_wall(L, face, sm + k * (w / 2 - 0.02), height / 2, 0.04, height, depth, C['cab'], collide=False)
    on_wall(L, face, sm, height - 0.025, w - 0.08, 0.05, depth, C['cab'], collide=False)
    on_wall(L, face, sm, 0.06, w - 0.08, 0.12, depth, C['cab'], collide=False)
    if w > 1.2:
        on_wall(L, face, sm, height / 2, 0.04, height - 0.1, 0.04, C['cab'], off=depth - 0.04, collide=False)
    rnd = random.Random(seed)
    cols = [(0.2, 0.5, 0.7), (0.7, 0.2, 0.2), (0.2, 0.6, 0.3), (0.15, 0.15, 0.18), (0.8, 0.6, 0.2)]
    for i in range(shelves):
        z = 0.12 + (height - 0.17) * (i + 1) / (shelves + 1) if shelves > 1 else 0.12 + (height - 0.17) / 2
        on_wall(L, face, sm, z, w - 0.08, 0.02, depth - 0.06, C['cab'], off=0.02, collide=False)
        for _ in range(2):
            ss = sm + rnd.uniform(-w / 2 + 0.2, w / 2 - 0.2)
            sz = rnd.uniform(0.08, 0.16)
            on_wall(L, face, ss, z + 0.01 + sz / 2, sz, sz, sz, rnd.choice(cols), off=0.12, collide=False)
    on_wall(L, face, sm, height / 2, w - 0.08, height - 0.17, 0.01, C['glass'], off=depth - 0.015,
            alpha=0.6, collide=False)


def shelf_unit(L, face, s0, s1, height=1.95, depth=0.40):
    w, sm = s1 - s0, (s0 + s1) / 2
    on_wall(L, face, sm, height / 2, w, height, depth, None, collide=True, visual=False)
    on_wall(L, face, sm, height / 2, w - 0.04, height, 0.02, C['shelf_unit'], off=0.012, collide=False)
    for k in (-1, 1):
        on_wall(L, face, sm + k * (w / 2 - 0.02), height / 2, 0.04, height, depth, C['shelf_unit'], collide=False)
    for i in range(6):
        z = 0.06 + i * (height - 0.08) / 5
        on_wall(L, face, sm, z, w - 0.08, 0.03, depth, C['shelf_unit'], collide=False)
    rnd = random.Random(5)
    for i in range(5):
        z = 0.08 + i * (height - 0.08) / 5
        for _ in range(2):
            sz = rnd.uniform(0.1, 0.2)
            on_wall(L, face, sm + rnd.uniform(-0.25, 0.25), z + sz / 2, sz, sz, sz,
                    rnd.choice([(0.2, 0.6, 0.6), (0.3, 0.3, 0.7), (0.7, 0.3, 0.2)]), off=0.08,
                    collide=False)


def bench(L, face, s0, s1):
    w, sm = s1 - s0, (s0 + s1) / 2
    on_wall(L, face, sm, 0.225, w, 0.45, 0.50, C['bench'], off=0.0, collide=True)
    on_wall(L, face, sm, 0.65, w, 0.40, 0.08, C['bench'], off=0.01, collide=False)


# --------------------------------------------------------------------- the floor
def structure():
    L = Link()
    # solid floor (collision only); no floor where the stairs go down
    L.box(8.8, 1.0, -0.05, 39.6, 38.0, 0.1, None, visual=False)           # x -11..28.6, y -18..20
    L.box(30.9, 2.35, -0.05, 4.6, 5.3, 0.1, None, visual=False)           # under the up flight
    # tiled floors (visual)
    for (x0, x1, y0, y1), tex in [(LOBBY, 'floor_lobby'), (MAIN, 'floor_main'),
                                  ((26.0, 28.6, -4.0, 4.0), 'floor_hall'),
                                  (TINK, 'floor_tink'), (WATER, 'floor_water')]:
        L.box((x0 + x1) / 2, (y0 + y1) / 2, -0.01, x1 - x0, y1 - y0, 0.02, None, collide=False, tex=tex)

    # lobby
    wall_y(L, -9.0, -1, -4.5 - T, 4.5 + T)
    wall_x(L, 4.5, +1, -9.0 - T, 0.0 + T, gaps=[(-7.0, -4.5)])
    wall_x(L, -4.5, -1, -9.0 - T, 0.0 + T, gaps=[(-7.0, -4.5)])
    wall_y(L, 0.0, +1, -4.5 - T, 4.5 + T, gaps=[(-1.5, 1.5)])
    # main corridor
    wall_x(L, 1.5, +1, 0.0, 26.0)
    wall_x(L, -1.5, -1, 0.0, 26.0)
    # stair hall
    wall_y(L, 26.0, -1, -4.0 - T, 4.0 + T, gaps=[(-1.5, 1.5)])
    wall_x(L, 4.0, +1, 26.0, 33.0 + T)
    wall_x(L, -4.0, -1, 26.0, 33.0 + T)
    wall_y(L, 33.0, +1, -4.0 - T, 4.0 + T)
    # Tinkerers' Lab corridor
    wall_y(L, -7.0, -1, 4.5, 18.0 + T)
    wall_y(L, -4.5, +1, 4.5, 18.0 + T)
    wall_x(L, 18.0, +1, -7.0 - T, -4.5 + T)
    # water-cooler corridor
    wall_y(L, -7.0, -1, -16.0 - T, -4.5)
    wall_y(L, -4.5, +1, -16.0 - T, -4.5)
    wall_x(L, -16.0, -1, -7.0 - T, -4.5 + T)
    return model('college_structure', L)


def stairs():
    """Stair hall (pictures 06, 08-10): up flight (north) behind a barrier, down flight
    (south) behind a parapet, a stair core with a red pillar between them."""
    L = Link()
    n = 12
    run = (STAIR_X1 - STAIR_X0) / n
    for k in range(n):
        x = STAIR_X0 + run * (k + 0.5)
        top = 0.16 * (k + 1)
        L.box(x, 2.15, top / 2, run, 3.7, top, C['step'])                  # up
        bot = -0.16 * (k + 1)
        L.box(x, -2.15, (bot - 2.3) / 2, run, 3.7, bot + 2.3, C['step'])  # down
        L.box(x + run / 2 - 0.01, 2.15, top + 0.005, 0.02, 3.7, 0.01, C['beam'], collide=False)
    # walls going down beside the down flight
    L.box(30.85, -4.0 - T / 2, -1.15, 4.7, T, 2.3, C['wall'])
    L.box(33.0 + T / 2, -2.15, -1.15, T, 4.0, 2.3, C['wall'])
    # stair core between the flights + red pillar at its end
    L.box(30.8, 0.0, H / 2 - 1.15, 4.4, 0.6, H + 2.3, C['wall'])
    L.box(28.45, 0.0, H / 2, 0.30, 0.66, H, C['pillar'])
    # barrier across the up flight (yellow/black) and parapet beside the down flight
    L.box(28.5, 2.15, 0.5, 0.06, 3.7, 1.0, None, tex='stripes')
    L.box(28.5, -2.15, 0.55, 0.20, 3.7, 1.1, C['wall'])
    L.box(28.5, -2.15, 1.11, 0.24, 3.7, 0.04, C['trim'], collide=False)
    # sloping handrails along both flights
    a = math.atan2(0.16, run)
    length = (STAIR_X1 - STAIR_X0) / math.cos(a)
    xm = (STAIR_X0 + STAIR_X1) / 2
    for y in (0.40, 3.92):
        L.cyl(xm, y, 0.9 + 0.96, 0.025, length, C['rail'], collide=False, pitch=math.pi / 2 - a)
    for y in (-0.40, -3.92):
        L.cyl(xm, y, 0.9 - 0.96, 0.025, length, C['rail'], collide=False, pitch=math.pi / 2 + a)
    # tall window and red strip behind (pictures 08, 10)
    on_wall(L, ('x', 33.0, -1), -1.4, 1.0, 0.7, 4.0, 0.02, C['sky'], glow=0.6)
    on_wall(L, ('x', 33.0, -1), -1.4, 1.0, 0.82, 4.12, 0.015, C['trim'])
    on_wall(L, ('x', 33.0, -1), -0.55, 0.85, 0.22, 4.3, 0.06, C['pillar'])
    # fire alarm box + fire exit sign
    on_wall(L, ('x', 33.0, -1), 2.2, 2.45, 0.30, 0.30, 0.06, C['red'])
    on_wall(L, ('y', 4.0, -1), 27.3, 2.2, 0.55, 0.18, 0.02, tex='fire_exit')
    plant(L, 26.4, 3.6)
    plant(L, 26.4, -3.6)
    return model('stair_hall', L)


def main_corridor():
    L = Link()
    N, S = ('y', 1.5, -1), ('y', -1.5, +1)
    # north wall (left when looking down the corridor from the start)
    door(L, N, 0.95, 'lilac', 'nb208')
    on_wall(L, N, 2.75, 1.75, 1.25, 1.10, 0.01, tex='venn', off=0.002)
    on_wall(L, N, 4.55, 1.75, 1.50, 1.30, 0.01, tex='recruiters', off=0.002)
    bench(L, N, 2.3, 4.9)
    window(L, N, 6.8)
    door(L, N, 8.8, 'dark', 'nb210')
    on_wall(L, N, 10.9, 1.60, 1.20, 0.90, 0.02, tex='notice', off=0.002)
    window(L, N, 12.7)
    door(L, N, 14.6, 'dark', 'nb212')
    plant(L, 15.9, 1.12)
    window(L, N, 17.5)
    door(L, N, 19.6, 'wood', 'nb214')
    on_wall(L, N, 21.0, 1.95, 0.42, 0.22, 0.01, tex='cctv', off=0.002)
    window(L, N, 22.5)
    door(L, N, 24.4, 'dark', 'nb216', plate_side=-1)
    on_wall(L, N, 25.5, 2.35, 0.55, 0.18, 0.02, tex='fire_exit', off=0.002)
    # south wall (right)
    window(L, S, 1.1)
    on_wall(L, S, 2.35, 1.65, 0.42, 0.22, 0.01, tex='cctv', off=0.002)
    door(L, S, 3.4, 'wood')
    on_wall(L, S, 4.25, 1.95, 0.30, 0.26, 0.015, tex='faculty', off=0.002)
    on_wall(L, S, 4.25, 1.62, 0.26, 0.14, 0.015, tex='room217', off=0.002)
    cabinet(L, S, 4.65, 6.25, 2.15, seed=1)
    cabinet(L, S, 6.25, 7.85, 2.15, seed=2)
    on_wall(L, S, 6.25, 2.45, 0.80, 0.42, 0.06, tex='clock', off=0.002)
    cabinet(L, S, 8.2, 9.8, 0.95, shelves=1, seed=3)
    window(L, S, 9.0, w=1.4, z0=1.30, z1=2.30)
    door(L, S, 10.9, 'dark', 'nb209')
    cabinet(L, S, 11.9, 13.5, 0.95, shelves=1, seed=4)
    window(L, S, 12.7, w=1.4, z0=1.30, z1=2.30)
    shelf_unit(L, S, 13.75, 14.65)
    window(L, S, 16.0)
    door(L, S, 17.7, 'dark', 'nb211')
    window(L, S, 19.6)
    door(L, S, 21.3, 'wood', 'nb213')
    plant(L, 22.75, -1.12)
    door(L, S, 24.3, 'dark', 'nb215', plate_side=-1)
    # department sign hanging in front of the stair hall (picture 06)
    hanging_sign(L, 25.3, 0.0, 2.45, 2.6, 0.56, 'dept_banner', across='y')
    ceiling_corridor(L, MAIN, 'x', 3.5, fans=[(3.5, 0), (10.5, 0), (17.5, 0), (24.0, 0)],
                     lights=[1.75, 7.0, 14.0, 21.0])
    return model('main_corridor', L)


def lobby():
    L = Link()
    W, E = ('x', -9.0, +1), ('x', 0.0, -1)
    N, S = ('y', 4.5, -1), ('y', -4.5, +1)
    # lift (picture 12)
    on_wall(L, W, 1.6, 1.15, 1.6, 2.3, 0.05, C['steel_d'])
    for k in (-1, 1):
        on_wall(L, W, 1.6 + k * 0.33, 1.08, 0.64, 2.1, 0.02, C['steel'], off=0.05)
    on_wall(L, W, 1.6, 2.55, 0.62, 0.28, 0.02, tex='lift', off=0.002)
    # fire exit door
    door(L, W, -1.8, 'dark')
    on_wall(L, W, -1.8, 2.45, 0.60, 0.20, 0.02, tex='fire_exit', off=0.002)
    # grey floor mats (visual)
    for x, y, sx, sy in [(-7.7, 1.6, 1.3, 1.7), (-3.2, 2.7, 1.8, 1.0), (-3.2, -2.7, 1.8, 1.0)]:
        L.box(x, y, 0.003, sx, sy, 0.004, C['mat'], collide=False)
    # direction sign hanging in the middle (pictures 11, 12)
    hanging_sign(L, -4.2, 0.0, 2.45, 3.6, 0.54, 'direction', across='y')
    # quote banners over the two side corridors (pictures 11, 13, 14)
    on_wall(L, N, -5.75, 2.72, 2.3, 0.50, 0.03, tex='quote_learn', off=0.0)
    on_wall(L, S, -5.75, 2.72, 2.3, 0.50, 0.03, tex='quote_think', off=0.0)
    # vision / mission posters and notices
    for face, xs in [(N, (-2.6, -1.7)), (S, (-2.6, -1.7))]:
        on_wall(L, face, xs[0], 1.65, 0.62, 0.88, 0.01, tex='vision', off=0.002)
        on_wall(L, face, xs[1], 1.65, 0.62, 0.88, 0.01, tex='mission', off=0.002)
    on_wall(L, N, -3.5, 1.70, 0.40, 0.21, 0.01, tex='cctv', off=0.002)
    on_wall(L, S, -8.0, 1.60, 1.10, 0.82, 0.02, tex='notice', off=0.002)
    on_wall(L, E, 3.0, 1.60, 1.10, 0.82, 0.02, tex='notice', off=0.002)
    window(L, N, -8.1, w=1.2)
    window(L, E, -3.0, w=1.6)
    for x, y in [(-8.6, 4.1), (-8.6, -4.1), (-0.4, 4.1), (-0.4, -4.1), (-0.4, 1.95)]:
        plant(L, x, y)
    # ceiling
    for x in (-7.5, -4.5, -1.5):
        L.box(x, 0.0, 2.85, 0.3, 9.0, 0.3, C['beam'], collide=False)
    for x, y in [(-6.0, 2.5), (-6.0, -2.5), (-2.4, 0.0)]:
        L.box(x, y, 2.96, 1.2, 0.18, 0.04, C['light'], collide=False, glow=1.0)
    fan(L, -6.5, 0.0)
    fan(L, -2.0, 2.6)
    fan(L, -2.0, -2.6)
    return model('lobby', L)


def tinkerers_corridor():
    L = Link()
    W, E, END = ('x', -7.0, +1), ('x', -4.5, -1), ('y', 18.0, -1)
    door(L, W, 7.0, 'wood', 'nb220', plate_side=1)
    on_wall(L, W, 8.15, 1.65, 0.42, 0.46, 0.02, tex='tinkerers', off=0.002)
    window(L, W, 9.6)
    door(L, W, 11.6, 'wood', 'nb221')
    window(L, W, 13.8)
    door(L, W, 16.0, 'dark', 'nb222')
    window(L, E, 6.2)
    on_wall(L, E, 8.0, 1.65, 0.55, 0.78, 0.01, tex='vision', off=0.002)
    on_wall(L, E, 8.7, 1.65, 0.55, 0.78, 0.01, tex='mission', off=0.002)
    door(L, E, 10.3, 'dark', 'nb223')
    window(L, E, 12.6)
    on_wall(L, E, 14.4, 1.60, 1.10, 0.82, 0.02, tex='notice', off=0.002)
    door(L, E, 16.3, 'wood', 'nb224', plate_side=-1)
    window(L, END, -5.75, w=1.4)
    plant(L, -4.88, 12.0)
    plant(L, -6.62, 17.6)
    plant(L, -4.88, 17.6)
    hanging_sign(L, -5.75, 16.9, 2.45, 2.1, 0.50, 'quote_engineers', across='x')
    ceiling_corridor(L, TINK, 'y', 3.5, fans=[(-5.75, 9.0), (-5.75, 14.0)], lights=[6.5, 11.5, 15.5])
    return model('tinkerers_corridor', L)


def water_corridor():
    L = Link()
    W, E, END = ('x', -7.0, +1), ('x', -4.5, -1), ('y', -16.0, +1)
    # water cooler niche (picture 15) on the left when walking in from the lobby
    on_wall(L, E, -6.0, 1.15, 1.0, 2.3, 0.55, C['cooler'], collide=True)
    on_wall(L, E, -6.0, 0.45, 1.0, 0.9, 0.08, (0.40, 0.39, 0.40), off=0.55)
    on_wall(L, E, -6.95, 1.70, 0.36, 0.30, 0.015, tex='water_cooler', off=0.002)
    # small black table (legs are solid; the robot is wider than the gap between them)
    tx, ty = -4.82, -7.55
    L.box(tx, ty, 0.56, 0.45, 0.40, 0.03, C['table'])
    for dx in (-1, 1):
        for dy in (-1, 1):
            L.box(tx + dx * 0.2, ty + dy * 0.17, 0.27, 0.03, 0.03, 0.54, C['table'])
    on_wall(L, E, -8.2, 1.95, 0.55, 0.18, 0.02, tex='fire_exit', off=0.002)
    on_wall(L, E, -8.9, 1.15, 0.30, 0.55, 0.14, C['red'])         # fire extinguisher box
    door(L, E, -10.0, 'wood', 'nb201')
    door(L, E, -13.6, 'dark', 'nb203')
    door(L, W, -8.2, 'dark', 'nb202', plate_side=-1)
    window(L, W, -10.6)
    door(L, W, -12.9, 'wood', 'nb204', plate_side=-1)
    window(L, W, -15.0, w=1.2)
    window(L, END, -5.75, w=1.4)
    on_wall(L, W, -6.0, 1.60, 1.10, 0.82, 0.02, tex='notice', off=0.002)
    plant(L, -4.88, -11.6)
    plant(L, -6.62, -15.6)
    plant(L, -4.88, -15.6)
    hanging_sign(L, -5.75, -9.6, 2.45, 2.3, 0.50, 'quote_step', across='x')
    ceiling_corridor(L, WATER, 'y', 3.5, fans=[(-5.75, -8.0), (-5.75, -13.0)], lights=[-6.5, -11.0, -15.0])
    return model('water_cooler_corridor', L)


def lights():
    pts = [(3.0, 0), (9.5, 0), (16.0, 0), (22.5, 0), (27.2, 0), (-6.0, 2.5), (-6.0, -2.5),
           (-2.0, 0), (-5.75, 8.0), (-5.75, 14.5), (-5.75, -8.0), (-5.75, -13.5)]
    out = []
    for i, (x, y) in enumerate(pts):
        out.append(f'''
    <light type="point" name="ceiling_light_{i}">
      <pose>{x} {y} 2.7 0 0 0</pose>
      <diffuse>0.50 0.49 0.46 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>9</range><constant>0.4</constant><linear>0.06</linear><quadratic>0.015</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>''')
    return ''.join(out)


def world():
    models = (structure() + stairs() + main_corridor() + lobby() + tinkerers_corridor()
              + water_corridor())
    return f'''<?xml version="1.0"?>
<!-- AUTO-GENERATED by tools/generate_college_world.py - edit that script, not this file -->
<sdf version="1.9">
  <world name="college">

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
      <ambient>0.62 0.62 0.62 1</ambient>
      <background>0.78 0.84 0.90 1</background>
      <shadows>false</shadows>
    </scene>

    <light name="sun" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.65 0.65 0.63 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 0.2 -1</direction>
    </light>
{lights()}
{models}
  </world>
</sdf>
'''


# --------------------------------------------------------------------- navigation map
def write_map(res=0.05, x0=-10.0, y0=-17.0, x1=34.0, y1=19.0):
    import numpy as np
    from PIL import Image

    nx, ny = int(round((x1 - x0) / res)), int(round((y1 - y0) / res))
    xs = x0 + (np.arange(nx) + 0.5) * res
    ys = y0 + (np.arange(ny) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)                     # row j = y, column i = x
    free = np.zeros_like(X, dtype=bool)
    for ax0, ax1, ay0, ay1 in (LOBBY, MAIN, HALL, TINK, WATER):
        free |= (X >= ax0) & (X <= ax1) & (Y >= ay0) & (Y <= ay1)
    occ = np.zeros_like(free)
    for kind, p in COLLISIONS:
        if kind == 'box':
            cx, cy, cz, sx, sy, sz, yaw = p
            if cz + sz / 2 < MAP_Z0 or cz - sz / 2 > MAP_Z1:
                continue
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = X - cx, Y - cy
            u, v = c * dx + s * dy, -s * dx + c * dy
            occ |= (np.abs(u) <= sx / 2 + res / 2) & (np.abs(v) <= sy / 2 + res / 2)
        else:
            cx, cy, cz, r, h = p
            if cz + h / 2 < MAP_Z0 or cz - h / 2 > MAP_Z1:
                continue
            occ |= (X - cx) ** 2 + (Y - cy) ** 2 <= (r + res / 2) ** 2
    img = np.full(X.shape, 205, dtype=np.uint8)      # unknown
    img[free] = 254
    img[occ & (free | _near(free, 6))] = 0           # walls/obstacles seen from inside
    Image.fromarray(np.flipud(img)).save(MAP_OUT + '.pgm')
    with open(MAP_OUT + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(MAP_OUT)}.pgm\nmode: trinary\nresolution: {res}\n'
                f'origin: [{x0}, {y0}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def _near(mask, n):
    out = mask.copy()
    for _ in range(n):
        g = out.copy()
        g[1:, :] |= out[:-1, :]
        g[:-1, :] |= out[1:, :]
        g[:, 1:] |= out[:, :-1]
        g[:, :-1] |= out[:, 1:]
        out = g
    return out


if __name__ == '__main__':
    n = len(college_textures.make_all())
    with open(OUT, 'w') as f:
        f.write(world())
    print('wrote', os.path.relpath(OUT), f'and {n} textures')
    if '--no-map' not in sys.argv:
        write_map()
        print('wrote', os.path.relpath(MAP_OUT) + '.yaml/.pgm')
