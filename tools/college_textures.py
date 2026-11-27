#!/usr/bin/env python3
"""
Draws the sign / poster / floor textures used by worlds/college.world
(PNG files in textures/college/).  Needs Pillow:  pip install pillow

Called by tools/generate_college_world.py - you do not need to run it yourself.
"""
import os
import random

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, '..', 'textures', 'college')

NAVY = (24, 36, 84)
WHITE = (255, 255, 255)
BLACK = (20, 20, 22)


def font(size, bold=True):
    names = (['DejaVuSans-Bold.ttf', 'LiberationSans-Bold.ttf', 'Arial Bold.ttf', 'arialbd.ttf']
             if bold else ['DejaVuSans.ttf', 'LiberationSans-Regular.ttf', 'Arial.ttf', 'arial.ttf'])
    for n in names:
        try:
            return ImageFont.truetype(n, size)
        except OSError:
            continue
    return ImageFont.load_default()


def centred(d, box, text, f, fill, spacing=6):
    x0, y0, x1, y1 = box
    l, t, r, b = d.multiline_textbbox((0, 0), text, font=f, spacing=spacing, align='center')
    d.multiline_text(((x0 + x1 - (r - l)) / 2 - l, (y0 + y1 - (b - t)) / 2 - t), text, font=f,
                     fill=fill, spacing=spacing, align='center')


def fit_font(d, text, max_w, max_h, start=200, bold=True, spacing=6):
    s = start
    while s > 8:
        f = font(s, bold)
        l, t, r, b = d.multiline_textbbox((0, 0), text, font=f, spacing=spacing, align='center')
        if r - l <= max_w and b - t <= max_h:
            return f
        s -= 2
    return font(8, bold)


def plate(text, w, h, bg, fg, border=None, bw=8, pad=0.12):
    """Rectangular sign with centred text that fills it."""
    im = Image.new('RGB', (w, h), bg)
    d = ImageDraw.Draw(im)
    if border:
        d.rectangle([bw // 2, bw // 2, w - bw // 2 - 1, h - bw // 2 - 1], outline=border, width=bw)
    f = fit_font(d, text, w * (1 - 2 * pad), h * (1 - 2 * pad))
    centred(d, (0, 0, w, h), text, f, fg)
    return im


def tiles(w_m, h_m, tile=0.6, ppm=40, base=(236, 230, 216), grout=(200, 193, 180)):
    """Floor tiles, w_m x h_m metres of floor in the picture."""
    w, h = max(8, int(w_m * ppm)), max(8, int(h_m * ppm))
    im = Image.new('RGB', (w, h), base)
    d = ImageDraw.Draw(im)
    rnd = random.Random(int(w_m * 100 + h_m))
    step = tile * ppm
    for i in range(int(w_m / tile) + 1):
        for j in range(int(h_m / tile) + 1):
            v = rnd.randint(-5, 5)
            c = tuple(min(255, max(0, b + v)) for b in base)
            d.rectangle([i * step + 1, j * step + 1, (i + 1) * step - 1, (j + 1) * step - 1], fill=c)
    for i in range(int(w_m / tile) + 2):
        d.line([(i * step, 0), (i * step, h)], fill=grout, width=1)
    for j in range(int(h_m / tile) + 2):
        d.line([(0, j * step), (w, j * step)], fill=grout, width=1)
    return im


def direction_sign():
    w, h = 1600, 240
    im = Image.new('RGB', (w, h), BLACK)
    d = ImageDraw.Draw(im)
    d.polygon([(0, 0), (190, 0), (230, h // 2), (190, h), (0, h)], fill=(200, 30, 40))
    centred(d, (0, 0, 200, h), '2', font(170), WHITE)
    items = [('→', 'FACULTY\nSTUDENT'), ('→', 'FIRE\nEXIT'),
             ('↲', 'LIFT'), ('←', 'FACULTY\nSTUDENT')]
    cw = (w - 260) / 4
    for i, (arrow, label) in enumerate(items):
        x0 = 260 + i * cw
        centred(d, (x0, 20, x0 + cw, 120), arrow, font(90), WHITE)
        centred(d, (x0, 120, x0 + cw, 225), label, font(36), WHITE, spacing=4)
    return im


def quote(text, w, h, bg, fg, border=None, bw=18):
    im = plate('“ ' + text + ' ”', w, h, bg, fg, border, bw, pad=0.1)
    return im


def recruiters():
    w, h = 800, 700
    im = Image.new('RGB', (w, h), WHITE)
    d = ImageDraw.Draw(im)
    d.rectangle([6, 6, w - 7, h - 7], outline=BLACK, width=12)
    centred(d, (0, 20, w, 110), 'OUR RECRUITERS', font(64), BLACK)
    cols = [(230, 150, 30), (140, 50, 150), (40, 60, 150), (30, 140, 70), (200, 40, 40),
            (60, 60, 60), (30, 120, 200), (210, 180, 30)]
    rnd = random.Random(7)
    for r in range(9):
        for c in range(3):
            x0 = 60 + c * 240
            y0 = 130 + r * 60
            d.rectangle([x0, y0, x0 + 190, y0 + 36], fill=rnd.choice(cols))
    return im


def venn():
    w, h = 800, 700
    im = Image.new('RGB', (w, h), WHITE)
    d = ImageDraw.Draw(im)
    d.rectangle([4, 4, w - 5, h - 5], outline=(200, 200, 200), width=6)
    circles = [((250, 220), (60, 140, 230), 'Electronics'), ((550, 220), (235, 125, 60), 'Mechanical'),
               ((250, 480), (40, 170, 190), 'Computers'), ((550, 480), (230, 100, 70), 'Control')]
    for (cx, cy), col, label in circles:
        d.ellipse([cx - 170, cy - 140, cx + 170, cy + 140], fill=col)
        centred(d, (cx - 160, cy - 60, cx + 160, cy + 60), label, font(44), WHITE)
    d.ellipse([260, 250, 540, 450], fill=WHITE, outline=NAVY, width=8)
    centred(d, (270, 270, 530, 430), 'Mechatronics\nEngineering', font(38), NAVY)
    return im


def clock():
    w, h = 500, 300
    im = Image.new('RGB', (w, h), (15, 15, 15))
    d = ImageDraw.Draw(im)
    centred(d, (0, 10, w, 200), '15:29', font(170), (240, 30, 30))
    centred(d, (0, 200, w, 290), 'MECHATRONICS', font(56), WHITE)
    return im


def poster(title, w=420, h=600):
    im = Image.new('RGB', (w, h), NAVY)
    d = ImageDraw.Draw(im)
    d.ellipse([w / 2 - 55, 35, w / 2 + 55, 145], fill=WHITE)
    d.ellipse([w / 2 - 35, 55, w / 2 + 35, 125], fill=(220, 170, 40))
    centred(d, (0, 160, w, 230), title, font(56), WHITE)
    rnd = random.Random(len(title))
    y = 260
    while y < h - 40:
        d.rectangle([40, y, 40 + rnd.randint(220, w - 80), y + 12], fill=(190, 198, 225))
        y += 34
    return im


def notice_board():
    w, h = 700, 520
    im = Image.new('RGB', (w, h), (176, 128, 80))
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, w - 1, h - 1], outline=(110, 75, 40), width=22)
    rnd = random.Random(3)
    for _ in range(9):
        x, y = rnd.randint(40, w - 200), rnd.randint(40, h - 200)
        col = rnd.choice([(255, 255, 255), (255, 245, 160), (190, 225, 255), (255, 210, 210)])
        d.rectangle([x, y, x + rnd.randint(110, 170), y + rnd.randint(120, 160)], fill=col,
                    outline=(150, 150, 150))
        d.ellipse([x + 45, y + 4, x + 57, y + 16], fill=(210, 40, 40))
    return im


def stripes(w=800, h=200):
    im = Image.new('RGB', (w, h), (240, 200, 30))
    d = ImageDraw.Draw(im)
    for i in range(-h, w, 80):
        d.polygon([(i, h), (i + 40, h), (i + 40 + h, 0), (i + h, 0)], fill=BLACK)
    return im


def make_all():
    os.makedirs(OUT_DIR, exist_ok=True)
    T = {}
    T['dept_banner'] = plate('DEPARTMENT OF\nMECHATRONICS ENGINEERING', 1300, 280, WHITE, BLACK,
                             (150, 150, 150), 14, pad=0.1)
    T['direction'] = direction_sign()
    T['quote_think'] = quote('Think like an engineer:\nmeasure, build, improve.', 1200, 280,
                             WHITE, NAVY, (40, 90, 200))
    T['quote_learn'] = quote('Learn. Build. Innovate.\nFor a better tomorrow.', 1200, 280,
                             (110, 40, 170), WHITE)
    T['quote_engineers'] = quote('Engineers turn ideas\ninto reality.', 1100, 260,
                                 (235, 110, 30), WHITE)
    T['quote_step'] = quote('Every small step brings you\ncloser to success.', 1200, 260,
                            WHITE, (40, 40, 40), (210, 40, 40))
    T['recruiters'] = recruiters()
    T['venn'] = venn()
    T['clock'] = clock()
    T['vision'] = poster('VISION')
    T['mission'] = poster('MISSION')
    T['notice'] = notice_board()
    T['stripes'] = stripes()
    T['lift'] = plate('LIFT', 400, 180, BLACK, WHITE, pad=0.18)
    T['fire_exit'] = plate('FIRE EXIT →', 600, 200, (20, 150, 60), WHITE, pad=0.15)
    T['water_cooler'] = plate('WATER\nCOOLER', 360, 300, (225, 225, 228), BLACK, (120, 120, 120), 8)
    T['tinkerers'] = plate("TINKERERS'\nLAB", 400, 440, (45, 48, 55), WHITE, pad=0.15)
    T['faculty'] = plate('FACULTY\nROOM', 300, 260, (175, 175, 180), BLACK, pad=0.12)
    T['room217'] = plate('217', 300, 160, (235, 235, 235), BLACK, (90, 90, 90), 8)
    T['cctv'] = plate('YOU ARE UNDER\nCCTV CAMERA\nSURVEILLANCE', 420, 220, (250, 205, 20), BLACK,
                      pad=0.1)
    rooms = {
        'nb208': 'NB-208\nROBOTICS &\nMECHATRONICS\nRESEARCH LAB',
        'nb210': 'NB-210\nCLASSROOM', 'nb212': 'NB-212\nCAD / CAM LAB',
        'nb214': 'NB-214\nPLC & AUTOMATION\nLAB', 'nb216': 'NB-216\nSEMINAR HALL',
        'nb209': 'NB-209\nHOD OFFICE', 'nb211': 'NB-211\nELECTRONICS LAB',
        'nb213': 'NB-213\nSTAFF ROOM', 'nb215': 'NB-215\nSTORE',
        'nb201': 'NB-201\nCLASSROOM', 'nb202': 'NB-202\nCLASSROOM', 'nb203': 'NB-203\nDRAWING HALL',
        'nb204': 'NB-204\nLIBRARY', 'nb220': "NB-220\nTINKERERS' LAB",
        'nb221': 'NB-221\n3D PRINTING', 'nb222': 'NB-222\nWORKSHOP',
        'nb223': 'NB-223\nPROJECT LAB', 'nb224': 'NB-224\nIoT LAB',
    }
    for k, v in rooms.items():
        T[k] = plate(v, 360, 300, (240, 240, 236), (30, 30, 60), (80, 80, 120), 8, pad=0.1)
    # floors. On the top face of a box Gazebo lays the picture's width along the
    # box's y axis and its height along x, so the sizes are given as (y, x).
    T['floor_lobby'] = tiles(9.0, 9.0)
    T['floor_main'] = tiles(3.0, 26.0)
    T['floor_hall'] = tiles(8.0, 2.6)
    T['floor_tink'] = tiles(13.5, 2.5)
    T['floor_water'] = tiles(11.5, 2.5)
    for name, im in T.items():
        im.save(os.path.join(OUT_DIR, name + '.png'), optimize=True)
    return sorted(T)


if __name__ == '__main__':
    print(len(make_all()), 'textures written to', os.path.relpath(OUT_DIR))
