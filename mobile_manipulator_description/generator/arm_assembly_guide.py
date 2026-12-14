"""Pictures for the follower arm's assembly guide (CAD/SCARA_arm/assembly_guide/).

    cd mobile_manipulator_description/generator && python3 arm_assembly_guide.py ../../CAD/SCARA_arm

Reads only the exported files of CAD/SCARA_arm (export_all.py): assembly_stl/ (every printed part and purchased part in
its assembled place, arm frame, mm) and fasteners_by_location.csv (every screw, insert and nut: part, size, length,
position and direction). So the pictures always match the last export: run export_all.py first, then this.

Each fastener in the CSV: the point is where it starts (screw: under its head; insert: its open end, flush with the
surface) and it runs `length` along the direction (screw: head -> tip; insert: into the part).

Writes insert_<part>.png (each part that gets heat-set inserts, seen from the side they are pressed in from, every
insert drawn in its colour and numbered), step_<n>_<name>.png (exploded views of each assembly stage, screws pulled
out along their axis) and overview.png. A small z-buffer rasterizer (numpy + numba), not matplotlib: matplotlib sorts
whole triangles and would draw inserts in front of the plastic around them.
"""
import csv, math, os, sys
import numpy as np
from numba import njit
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), '..', '..', 'CAD', 'SCARA_arm'))
ASM = os.path.join(ROOT, 'assembly_stl')
OUT = os.path.join(ROOT, 'assembly_guide')
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
FONT_B = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
W, H, SS = 1600, 1100, 2          # picture size, supersampling

# ------------------------------------------------------------------ meshes
def read_stl(path):
    with open(path, 'rb') as f:
        data = f.read()
    n = int(np.frombuffer(data, '<u4', 1, 80)[0])
    if 84 + n * 50 == len(data):
        rec = np.frombuffer(data, np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), n, 84)
        return rec['v'].astype(np.float64)
    pts = [list(map(float, l.split()[1:])) for l in data.decode().splitlines() if l.strip().startswith('vertex')]
    return np.array(pts).reshape(-1, 3, 3)


PART_FILES = {
    'base_top': '01_base_top', 'base_bottom': '02_base_bottom', 'upper_arm_top': '03_upper_arm_top',
    'upper_arm_bottom': '04_upper_arm_bottom', 'forearm_top': '05_forearm_top', 'forearm_bottom': '06_forearm_bottom',
    'wrist_top': '07_wrist_top', 'wrist_bottom': '08_wrist_bottom', 'pitch_housing_horn': '09_pitch_housing_horn',
    'pitch_housing_idler': '10_pitch_housing_idler', 'tilt_fork_horn': '11_tilt_fork_horn',
    'tilt_fork_idler': '12_tilt_fork_idler', 'camera_cradle': '13_camera_cradle',
    'roll_yoke_gripper_housing': '14_roll_yoke_gripper_housing', 'gripper_front_plate': '15_gripper_front_plate',
    'pinion_24T_m1': '16_pinion_24T_m1', 'finger_carrier_right': '17_finger_carrier_right',
    'finger_carrier_left': '18_finger_carrier_left', 'finger_right': '19_finger_right', 'finger_left': '20_finger_left'}
BOUGHT = ['servo_shoulder_STS3215', 'servo_elbow_STS3215', 'servo_wrist_pan_STS3215', 'servo_pitch_STS3215',
          'servo_roll_STS3215', 'servo_gripper_STS3215', 'bearing_6808_J1_bottom', 'bearing_6808_J1_top',
          'bearing_6808_J2_bottom', 'bearing_6808_J2_top', 'bearing_6808_J3_bottom', 'bearing_6808_J3_top',
          'bearing_6808_pitch_bottom', 'bearing_6808_pitch_top', 'MGN9_rail_170', 'MGN9H_block_left',
          'MGN9H_block_right', 'wrist_cam_OV_32x32']
MESH = {}


def mesh(name):
    if name not in MESH:
        f = PART_FILES.get(name)
        MESH[name] = read_stl(os.path.join(ASM, f + '.stl') if f else os.path.join(ASM, 'purchased', name + '.stl'))
    return MESH[name]


def number(name):
    return PART_FILES[name][:2] if name in PART_FILES else ''


# ------------------------------------------------------------------ fasteners
FAST = []
with open(os.path.join(ROOT, 'fasteners_by_location.csv')) as f:
    for r in csv.DictReader(f):
        FAST.append(dict(part=r['goes in part'], type=r['type'], size=r['size'], L=float(r['length_mm'] or 0),
                         purpose=r['purpose'], p=np.array([float(r['x_arm']), float(r['y_arm']), float(r['z_arm'])]),
                         d=np.array([float(r['dir_x']), float(r['dir_y']), float(r['dir_z'])])))

INSERT_COL = {('M3', 4): (0.17, 0.63, 0.17), ('M3', 6): (1.0, 0.50, 0.05), ('M3', 8): (0.84, 0.15, 0.16),
              ('M5', 8): (0.12, 0.47, 0.71)}
INSERT_OD = {'M3': 5.0, 'M5': 7.0}
INSERT_NAME = {('M3', 4): 'M3 × 4 (5 mm outside)', ('M3', 6): 'M3 × 6 (5 mm outside)', ('M3', 8): 'M3 × 8 (5 mm outside)',
               ('M5', 8): 'M5 × 8 (7 mm outside)'}


def _frame(d):
    d = d / np.linalg.norm(d)
    a = np.array([1.0, 0, 0]) if abs(d[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(d, a); u /= np.linalg.norm(u)
    return u, np.cross(d, u)


def cylinder(p0, d, r, L, seg=20):
    """Triangles of a closed cylinder from p0, length L along unit d."""
    u, v = _frame(d)
    ang = np.linspace(0, 2 * np.pi, seg + 1)[:-1]
    ring = np.array([np.cos(a) * u + np.sin(a) * v for a in ang]) * r
    a0, a1 = p0 + ring, p0 + d * L + ring
    T = []
    for i in range(seg):
        j = (i + 1) % seg
        T += [[a0[i], a0[j], a1[j]], [a0[i], a1[j], a1[i]], [p0, a0[j], a0[i]], [p0 + d * L, a1[i], a1[j]]]
    return np.array(T)


def hexprism(p0, d, s, L):
    return cylinder(p0, d, s / math.sqrt(3), L, seg=6)


HEAD = {'M2': (3.8, 1.6), 'M3': (5.5, 3.0), 'M5': (8.5, 5.0)}   # head diameter, height
SHAFT = {'M2': 2.0, 'M3': 3.0, 'M5': 5.0}


def fastener_tris(fa, pull=0.0):
    """(triangles, colour) of one fastener; screws pulled `pull` mm back out of their hole (exploded views)."""
    p, d = fa['p'], fa['d'] / np.linalg.norm(fa['d'])
    if fa['type'] == 'insert':
        L = fa['L'] or 6.0
        return cylinder(p, d, INSERT_OD[fa['size']] / 2, L), INSERT_COL.get((fa['size'], int(L)), (0.8, 0.6, 0.2))
    if fa['type'] == 'nut':
        q = p + d * pull
        return hexprism(q, d, 5.5, 2.4), (0.55, 0.55, 0.58)
    q = p - d * pull
    hd, hh = HEAD[fa['size']]
    head = cylinder(q - d * hh, d, hd / 2, hh)
    shaft = cylinder(q, d, SHAFT[fa['size']] / 2 * 0.92, max(fa['L'], 1.0), seg=14)
    col = (0.80, 0.68, 0.25) if fa['type'] == 'selftap' else (0.30, 0.31, 0.34)
    return np.vstack([head, shaft]), col


# ------------------------------------------------------------------ rasterizer
@njit(cache=True)
def _raster(P, C, ids, w, h, zb, img, ib):
    for t in range(P.shape[0]):
        x0, y0, z0 = P[t, 0]; x1, y1, z1 = P[t, 1]; x2, y2, z2 = P[t, 2]
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(area) < 1e-12:
            continue
        xmin = max(int(math.floor(min(x0, x1, x2))), 0); xmax = min(int(math.ceil(max(x0, x1, x2))), w - 1)
        ymin = max(int(math.floor(min(y0, y1, y2))), 0); ymax = min(int(math.ceil(max(y0, y1, y2))), h - 1)
        for y in range(ymin, ymax + 1):
            py = y + 0.5
            for x in range(xmin, xmax + 1):
                px = x + 0.5
                w0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) / area
                w1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) / area
                w2 = 1.0 - w0 - w1
                if w0 < 0 or w1 < 0 or w2 < 0:
                    continue
                z = w0 * z0 + w1 * z1 + w2 * z2
                if z > zb[y, x]:
                    zb[y, x] = z
                    img[y, x, 0] = C[t, 0]; img[y, x, 1] = C[t, 1]; img[y, x, 2] = C[t, 2]
                    ib[y, x] = ids[t]


def view_axes(az, el):
    a, e = math.radians(az), math.radians(el)
    v = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])   # toward the camera
    up = np.array([0, 0, 1.0]) if abs(v[2]) < 0.98 else np.array([-math.cos(a), -math.sin(a), 0])
    r = np.cross(up, v); r /= np.linalg.norm(r)
    return r, np.cross(v, r), v


def render(items, az, el, fit=None, margin=(330, 330, 140, 80)):
    """items: [(key, triangles (n, 3, 3) mm, rgb)]. Returns (PIL image, {key: (x, y) label anchor px}, project)."""
    r, u, v = view_axes(az, el)
    allT = np.vstack([t for _, t, _ in items])
    pts = (fit if fit is not None else allT.reshape(-1, 3))
    sx, sy = pts @ r, pts @ u
    L_, R_, T_, B_ = margin
    sc = min((W - L_ - R_) / (sx.max() - sx.min() + 1e-9), (H - T_ - B_) / (sy.max() - sy.min() + 1e-9))
    cx, cy = (sx.max() + sx.min()) / 2, (sy.max() + sy.min()) / 2
    ox, oy = L_ + (W - L_ - R_) / 2, T_ + (H - T_ - B_) / 2

    def project(p):
        p = np.atleast_2d(p)
        return np.c_[ox + (p @ r - cx) * sc, oy - (p @ u - cy) * sc]
    w, h = W * SS, H * SS
    P = np.empty((len(allT), 3, 3)); C = np.empty((len(allT), 3)); ids = np.empty(len(allT), np.int64)
    light = v + 0.45 * r + 0.6 * u; light /= np.linalg.norm(light)
    k = 0
    for i, (_, T, col) in enumerate(items):
        n = len(T)
        P[k:k + n, :, 0] = (ox + (T @ r - cx) * sc) * SS
        P[k:k + n, :, 1] = (oy - (T @ u - cy) * sc) * SS
        P[k:k + n, :, 2] = T @ v
        N = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
        sh = 0.42 + 0.58 * np.abs(N @ light)
        C[k:k + n] = np.clip(np.array(col)[None, :] * sh[:, None], 0, 1)
        ids[k:k + n] = i
        k += n
    zb = np.full((h, w), -1e18); img = np.ones((h, w, 3)); ib = np.full((h, w), -1, np.int64)
    _raster(P, C, ids, w, h, zb, img, ib)
    # outlines: where the item changes or the depth jumps
    edge = np.zeros((h, w), bool)
    for dy, dx in ((0, 1), (1, 0)):
        a, b = ib[:h - dy, :w - dx], ib[dy:, dx:]
        za, zb2 = zb[:h - dy, :w - dx], zb[dy:, dx:]
        e = (a != b) | ((a >= 0) & (np.abs(za - zb2) > 1.5))
        edge[:h - dy, :w - dx] |= e
    img[edge] *= 0.25
    im = Image.fromarray((img * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    anchors = {}
    for i, (key, _, _) in enumerate(items):
        ys, xs = np.nonzero(ib == i)
        if len(xs) > 30:
            # the visible pixel nearest the visible centroid
            mx, my = xs.mean(), ys.mean(); j = np.argmin((xs - mx) ** 2 + (ys - my) ** 2)
            anchors[key] = (xs[j] / SS, ys[j] / SS)
    return im, anchors, project


# ------------------------------------------------------------------ annotations
def font(s, bold=False):
    return ImageFont.truetype(FONT_B if bold else FONT, s)


def callouts(im, labels, col=(30, 30, 30)):
    """labels: [(anchor xy, text, colour)]: text in a column at the left / right edge, a line to the anchor."""
    d = ImageDraw.Draw(im); f = font(20)
    left = sorted([l for l in labels if l[0][0] < W / 2], key=lambda l: l[0][1])
    right = sorted([l for l in labels if l[0][0] >= W / 2], key=lambda l: l[0][1])
    for side, group in (('L', left), ('R', right)):
        if not group:
            continue
        hs = [len(t.split('\n')) * 24 + 10 for _, t, _ in group]
        ys = [max(130, min(H - 70 - hh, a[1] - hh / 2)) for (a, _, _), hh in zip(group, hs)]
        for i in range(1, len(ys)):            # push down to avoid overlaps
            ys[i] = max(ys[i], ys[i - 1] + hs[i - 1])
        over = ys[-1] + hs[-1] - (H - 62)
        if over > 0:
            ys = [y - over for y in ys]
            for i in range(len(ys) - 2, -1, -1):
                ys[i] = min(ys[i], ys[i + 1] - hs[i])
        for (a, t, c), y, hh in zip(group, ys, hs):
            tw = max(d.textlength(s, font=f) for s in t.split('\n'))
            x = 20 if side == 'L' else W - 20 - tw
            d.multiline_text((x, y), t, fill=c or col, font=f, spacing=4)
            lx = x + tw + 6 if side == 'L' else x - 6
            d.line([(lx, y + 12), a], fill=c or col, width=2)
            d.ellipse([a[0] - 4, a[1] - 4, a[0] + 4, a[1] + 4], fill=c or col)
    return im


def title(im, text, sub=''):
    import textwrap
    d = ImageDraw.Draw(im)
    d.text((24, 18), text, fill=(15, 15, 15), font=font(34, True))
    if sub:
        d.multiline_text((24, 62), '\n'.join(textwrap.wrap(sub, 128)), fill=(70, 70, 70), font=font(21), spacing=6)
    return im


def legend(im, rows):
    """rows: [(rgb 0..1, text)]: one strip of colour boxes along the bottom edge."""
    d = ImageDraw.Draw(im); f = font(19)
    x, y = 24, H - 42
    d.line([(0, y - 12), (W, y - 12)], fill=(200, 200, 200), width=1)
    for c, t in rows:
        cc = tuple(int(255 * v) for v in c)
        d.rectangle([x, y + 2, x + 24, y + 24], fill=cc, outline=(40, 40, 40))
        d.text((x + 32, y + 2), t, fill=(20, 20, 20), font=f)
        x += 32 + d.textlength(t, font=f) + 34
    return im


# ------------------------------------------------------------------ colours
PLA = (0.80, 0.84, 0.90)
PLA2 = (0.93, 0.86, 0.70)
GHOST = (0.90, 0.90, 0.90)
SERVO = (0.18, 0.18, 0.20)
BEAR = (0.70, 0.72, 0.76)
RAIL = (0.55, 0.58, 0.62)


def colour(name):
    if name.startswith('servo'):
        return SERVO
    if name.startswith('bearing'):
        return BEAR
    if name.startswith('MGN'):
        return RAIL
    if name.startswith('wrist_cam'):
        return (0.15, 0.45, 0.25)
    return PLA2 if name.endswith(('_bottom', '_idler')) or name in ('finger_carrier_left', 'finger_left') else PLA


# ------------------------------------------------------------------ insert maps
# parts that get inserts; twins = the same print used twice (03 = 05) or the mirror pair drawn together (19 + 20)
INSERT_PARTS = [('base_bottom', ['base_bottom'], '02'), ('upper_arm_top', ['upper_arm_top'], '03 and 05'),
                ('wrist_top', ['wrist_top'], '07'), ('pitch_housing_horn', ['pitch_housing_horn'], '09'),
                ('pitch_housing_idler', ['pitch_housing_idler'], '10'), ('tilt_fork_horn', ['tilt_fork_horn'], '11'),
                ('roll_yoke_gripper_housing', ['roll_yoke_gripper_housing'], '14'),
                ('finger_right', ['finger_right', 'finger_left'], '19 and 20')]
FACE = {   # (part, insert direction) -> the face the inserts go into, in plain words
    ('base_bottom', (0, 0, -1)): 'the split face (the top of this half)',
    ('base_bottom', (0, 0, 1)): 'underneath (the face that sits on the holder)',
    ('upper_arm_top', (0, 0, 1)): 'the split face (the underside of this half)',
    ('wrist_top', (0, 0, 1)): 'the split face (the underside of this half)',
    ('pitch_housing_horn', (0, -1, 0)): 'the split face (the flat face that meets part 10)',
    ('pitch_housing_horn', (0, 0, -1)): 'the top (the face that bolts under the wrist bracket 08)',
    ('pitch_housing_idler', (0, 0, -1)): 'the top (the face that bolts under the wrist bracket 08)',
    ('tilt_fork_horn', (0, -1, 0)): 'the split face (the flat face that meets part 12)',
    ('roll_yoke_gripper_housing', (-1, 0, 0)): 'the front (the face the front plate 15 covers)',
    ('finger_right', (1, 0, 0)): 'the back face (the face that bolts to the finger carrier)'}


def view_for(dirs, hint):
    """(az, el) looking INTO the insert holes (camera on the -dir side)."""
    if hint == 'down':
        return -75, 62.0
    if hint == 'up':
        return -75, -62.0
    d = -np.mean(dirs, axis=0); d /= np.linalg.norm(d)
    el = math.degrees(math.asin(max(-1, min(1, d[2]))))
    az = math.degrees(math.atan2(d[1], d[0]))
    # tilt a little so the part reads as 3-D
    return az + 20, max(-80, min(80, el + 18 if el < 60 else el - 10))


def insert_maps(part, parts, nums):
    """One picture per face that gets inserts: looking straight into the holes, a little tilted."""
    fs = [fa for fa in FAST if fa['part'] in parts and fa['type'] == 'insert']
    groups = {}
    for fa in fs:
        groups.setdefault(tuple(int(round(v)) for v in fa['d']), []).append(fa)
    out = []
    for gi, (dk, g) in enumerate(sorted(groups.items(), key=lambda kv: -len(kv[1]))):
        hint = 'down' if dk == (0, 0, -1) else 'up' if dk == (0, 0, 1) else None
        az, el = view_for(np.array([fa['d'] for fa in g]), hint)
        items = [(p, mesh(p), PLA) for p in parts]
        for k, fa in enumerate(g):
            t, c = fastener_tris(fa)
            items.append((f'ins{k}', t, c))
        im, anc, proj = render(items, az, el, margin=(330, 330, 150, 150))
        d = ImageDraw.Draw(im); f = font(22, True)
        used = {}
        for k, fa in enumerate(g):
            key = (fa['size'], int(fa['L']))
            used[key] = used.get(key, 0) + 1
            x, y = proj(fa['p'])[0]
            c = tuple(int(255 * v) for v in INSERT_COL[key])
            d.ellipse([x - 15, y - 15, x + 15, y + 15], outline=c, width=4)
            d.text((x + 22, y - 44), str(k + 1), fill=c, font=font(26, True), stroke_width=4, stroke_fill=(255, 255, 255))
        face = FACE[(part, dk)]
        split = ''
        many = f' (picture {gi + 1} of {len(groups)} for this part)' if len(groups) > 1 else ''
        pname = ' + '.join(PART_FILES[p][3:].replace('_', ' ') for p in parts)
        title(im, f'Part {nums}: {pname}', f'Inserts pressed in from {face}{split}{many}. Each ring = one insert; press it in flush with the surface.')
        purp = {}
        for fa in g:
            purp.setdefault((fa['purpose'], fa['size'], int(fa['L'])), 0)
            purp[(fa['purpose'], fa['size'], int(fa['L']))] += 1
        d.multiline_text((24, H - 46 - 30 * len(purp)), '\n'.join(f'{n} × {sz} × {L}: {p}' for (p, sz, L), n in purp.items()),
                         fill=(40, 40, 40), font=font(20), spacing=10)
        legend(im, [(INSERT_COL[k], f'{INSERT_NAME[k]}: {n} in this picture') for k, n in sorted(used.items())])
        name = f'insert_{nums.replace(" and ", "_")}_{part}' + (f'_{gi + 1}' if len(groups) > 1 else '')
        im.save(os.path.join(OUT, name + '.png'))
        out.append(name)
    return out


# ------------------------------------------------------------------ exploded steps
def step(name, heading, sub, parts, az, el, ghost=(), pull=25.0, labels=None, extra=(), fit_parts=None, legend_rows=None):
    """parts: {name: offset (x, y, z)}; fasteners of those parts move with them, screws pulled out by `pull`;
    ghost: parts already assembled (grey, no offset); extra: [(key, tris, rgb, label)]."""
    items, labs = [], []
    for g in ghost:
        items.append(('g_' + g, mesh(g), GHOST))
    for p, off in parts.items():
        off = np.array(off, float)
        items.append((p, mesh(p) + off, colour(p)))
        if p in PART_FILES:
            for k, fa in enumerate(fa for fa in FAST if fa['part'] == p):
                t, c = fastener_tris(fa, 0.0 if fa['type'] == 'insert' else pull)
                items.append((f'{p}_f{k}', t + off, c))
    for key, t, c, _ in extra:
        items.append((key, t, c))
    fit = np.vstack([t.reshape(-1, 3) for k, t, _ in items] if fit_parts is None else
                    [mesh(p).reshape(-1, 3) + np.array(parts.get(p, (0, 0, 0))) for p in fit_parts])
    im, anc, proj = render(items, az, el, fit=fit)
    lab = labels or {}
    for p in parts:
        if p in anc:
            t = lab.get(p, (f'{number(p)} ' if number(p) else '') + p.replace('_STS3215', ' (STS3215)').replace('_', ' '))
            labs.append((anc[p], t, None))
    for key, _, _, t in extra:
        if t and key in anc:
            labs.append((anc[key], t, None))
    callouts(im, labs)
    title(im, heading, sub)
    legend(im, legend_rows or ([(GHOST, 'already assembled')] if ghost else []) + [
        (INSERT_COL[('M3', 8)], 'insert M3×8'), (INSERT_COL[('M3', 6)], 'insert M3×6'), (INSERT_COL[('M3', 4)], 'insert M3×4'),
        ((0.30, 0.31, 0.34), 'socket-head screw'), ((0.80, 0.68, 0.25), 'M2 self-tapping')])
    im.save(os.path.join(OUT, name + '.png'))
    return name


def main():
    os.makedirs(OUT, exist_ok=True)
    made = []
    # overview
    allp = list(PART_FILES) + [b for b in BOUGHT]
    items = [(p, mesh(p), colour(p)) for p in allp]
    im, anc, _ = render(items, -58, 24, margin=(300, 300, 110, 60))
    callouts(im, [(anc[p], f'{number(p)} {p.replace("_", " ")}', None) for p in PART_FILES if p in anc and p not in
                  ('finger_left', 'finger_carrier_left', 'tilt_fork_idler', 'pitch_housing_idler')])
    title(im, 'Follower SCARA arm: the parts', 'Printed parts numbered as in print_ready_stl/. Dark: the 6 STS3215 servos.')
    im.save(os.path.join(OUT, 'overview.png')); made.append('overview')

    for part, parts, nums in INSERT_PARTS:
        made += insert_maps(part, parts, nums)

    S = {}
    # 1. shoulder: servo into the base, close it
    made.append(step('step_1_shoulder_servo', 'Step 1: shoulder servo in the base',
                     'Bearings into 01 and 02. Servo into 02, cable sockets UP. 2 × M2 from below, close with 01, 2 × M2 from above, 6 × M3 × 35 from the top.',
                     {'base_bottom': (0, 0, 0), 'bearing_6808_J1_bottom': (0, 0, -28), 'servo_shoulder_STS3215': (0, 0, 55),
                      'base_top': (0, 0, 120), 'bearing_6808_J1_top': (0, 0, 175)}, -50, 22, pull=40))
    # 2. upper arm onto the shoulder + elbow servo
    made.append(step('step_2_upper_arm', 'Step 2: upper arm (03 + 04) on the shoulder, elbow servo inside',
                     '04 under the base: its hub up through the bottom bearing onto the output horn, 4 × M3 × 6 (the screws that come with the servo). Elbow servo into 04 (sockets up). 03 on top: hub into the top bearing (no screws). Then 2 × M3 × 35 + 4 × M3 × 30 from below.',
                     {'upper_arm_bottom': (0, 0, -95), 'servo_elbow_STS3215': (0, 0, 30), 'bearing_6808_J2_bottom': (0, 0, -150),
                      'upper_arm_top': (0, 0, 150), 'bearing_6808_J2_top': (0, 0, 205)}, -60, 20,
                     ghost=('base_top', 'base_bottom', 'servo_shoulder_STS3215', 'bearing_6808_J1_bottom', 'bearing_6808_J1_top'), pull=35))
    # 3. forearm + wrist pan servo
    made.append(step('step_3_forearm', 'Step 3: forearm (05 + 06) on the elbow, wrist-pan servo inside',
                     'Exactly like step 2, one joint further out (05 / 06 are the same parts as 03 / 04).',
                     {'forearm_bottom': (0, 0, -95), 'servo_wrist_pan_STS3215': (0, 0, 30), 'bearing_6808_J3_bottom': (0, 0, -150),
                      'forearm_top': (0, 0, 150), 'bearing_6808_J3_top': (0, 0, 205)}, -60, 20,
                     ghost=('upper_arm_top', 'upper_arm_bottom', 'servo_elbow_STS3215', 'bearing_6808_J2_bottom', 'bearing_6808_J2_top'), pull=35))
    # 4. wrist bracket + pitch housing
    made.append(step('step_4_wrist_bracket_pitch_housing', 'Step 4: wrist bracket (07 + 08) and the pitch housing (09 + 10)',
                     'Pitch servo + its 2 bearings into 09 / 10, 2 × M2 each side, 2 × M3 × 30 through 10 into 09. Hang the housing under 08: 4 × M3 × 8 down into its M3 × 4 inserts. Then 08 onto the wrist-pan horn (4 × M3 × 6), 07 on top, 2 × M3 × 35.',
                     {'wrist_bottom': (0, 0, -40), 'wrist_top': (0, 0, 90), 'pitch_housing_horn': (0, -70, -130),
                      'pitch_housing_idler': (0, 70, -130), 'servo_pitch_STS3215': (0, 0, -130),
                      'bearing_6808_pitch_top': (0, -115, -130), 'bearing_6808_pitch_bottom': (0, 115, -130)}, -35, 16,
                     ghost=('forearm_top', 'forearm_bottom', 'servo_wrist_pan_STS3215'), pull=30))
    # 5. tilt fork + roll servo + camera
    made.append(step('step_5_tilt_fork_roll_camera', 'Step 5: tilt fork (11 + 12) with the roll servo, and the camera',
                     'Roll servo between 11 and 12 (4 × M2 through the fork base first). 12 onto the pitch horn (4 × M3 × 6), 11 into the other bearing. 2 × M3 × 35 + 4 × M3 × 20. Camera on 13 (4 × M2 × 8); 2 M3 nuts into the tube slots, then one M3 × 10 per cheek.',
                     {'tilt_fork_horn': (0, -80, 0), 'tilt_fork_idler': (0, 80, 0), 'servo_roll_STS3215': (0, 0, 0),
                      'camera_cradle': (0, 0, 90), 'wrist_cam_OV_32x32': (45, 0, 110)}, -30, 18,
                     ghost=('pitch_housing_horn', 'pitch_housing_idler', 'servo_pitch_STS3215', 'wrist_bottom', 'wrist_top'), pull=30))
    # 6. gripper
    made.append(step('step_6_gripper', 'Step 6: gripper (14 - 20)',
                     'Gripper servo into 14 (2 × M2). 14 onto the roll horn (4 × M3 × 6). Pinion 16 on the gripper horn (4 × M3 × 6). Rail on 15 (6 × M3 × 12 + nuts), 15 onto 14 (4 × M3 × 10). Carriers 17 / 18 on the blocks (4 × M3 × 8 each), fingers 19 / 20 on the carriers (2 × M3 × 10 each).',
                     {'roll_yoke_gripper_housing': (0, 0, 0), 'servo_gripper_STS3215': (-60, 0, 0), 'pinion_24T_m1': (40, 0, 0),
                      'gripper_front_plate': (80, 0, 0), 'MGN9_rail_170': (120, 0, 0), 'MGN9H_block_left': (150, 0, 0),
                      'MGN9H_block_right': (150, 0, 0), 'finger_carrier_left': (190, -15, 0), 'finger_carrier_right': (190, 15, 0),
                      'finger_left': (240, -30, 0), 'finger_right': (240, 30, 0)}, -32, 24,
                     ghost=('tilt_fork_horn', 'tilt_fork_idler', 'servo_roll_STS3215'), pull=25))
    print('\n'.join(m + '.png' for m in made))


if __name__ == '__main__':
    main()
