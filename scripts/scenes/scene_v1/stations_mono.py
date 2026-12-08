"""Fixed robot stations for scene_v1: named base poses (x, y, heading) the robot is DRIVEN to for arm training.

Not real navigation: drive_stations_mono.py moves the base between these marked coordinates on a fixed route. Run this file
to (re)compute them after a layout change; it writes stations.json (kept in git) and prints the table.

    python scripts/scenes/scene_v1/stations_mono.py           # no simulator needed

Stations (world frame = the robot's start pose, metres / degrees):
  home                      the start pose (0, 0, 0)
  <board>_<product>         one per product run on a board the mono arm reaches (rack_b0, rack2_b0, shelf_b1 / b2,
                            shelf2_b1 / b2): the base stops facing the board, with the run's centre product reachable
                            (grasp_plan: side grasp, or from above for short ones)
  table_<product>           one per table task product (the 4 short ones at the table edge)
Every station is checked against the furniture and walls with the robot's footprint (base 0.50 x 0.50 + the scene
camera reaching 0.34 m forward, + MARGIN), and gets an APPROACH point nearby with room to turn on the spot (TURN_R
clear all round): legs go station -> its approach -> (straight across, turning on the way) -> the next approach ->
straight in. When the straight line between two approach points is not clear for a turning robot, the leg goes via
HUB (the middle of the aisle).
Side grasps may enter up to grasp_plan_mono.ENTRY deg off straight in (2026-11-24; 'entry' in the station, deg).
Checked: kinematics (scara_ik, joint limits), footprints (2-D boxes) and the grasp poses (approach, grasp, lift, jaws
open) against the robot itself, the furniture and the other task products (collide.Checker); among the stops that pass,
the one with the most comfortable arm wins (COMFORT_R). NOT checked: the moves between the poses (pick_place plans those).
"""
import json, math, os, sys
import numpy as np
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '..', '..', 'common')); import repo_paths as RP   # every script folder + repo paths
sys.path.insert(0, here)
import assets as SA
import scene as SC
import grasp_plan_mono as G
import scara_ik as K

FOOT = dict(back=0.295, front=0.295, side=0.29) if G.LAYOUT == 'prototype_mono_easymech' else dict(back=0.225, front=0.235, side=0.225)
# EasyMech DRAFT: 152 mm wheels reach x +-0.291, y +-0.29 (frame 550 x 380); since 2026-12-08 the corner lidars (front-left,
# rear-right, centred on the frame's corners, above the wheels) stick out past the body: FOOT_EXTRA (robot frame u0, u1, v0, v1), so only those
# corners grow Mono holder:   # (0.25 / 0.26 / 0.25 on the 0.50 base until 2026-11-24)   # robot frame: base 0.50 x 0.50 + bumper (mono holder: the scene camera is
                                                # inside, x ~0.14; with the ring it reached x 0.341 -> front 0.34)
FOOT_EXTRA = [(0.229, 0.321, 0.144, 0.236), (-0.321, -0.229, -0.236, -0.144)] if G.LAYOUT == 'prototype_mono_easymech' else []
MARGIN = 0.02
TURN_R = max([math.hypot(FOOT['front'], FOOT['side'])] + [math.hypot(max(abs(a), abs(b)), max(abs(c), abs(d)))
              for a, b, c, d in FOOT_EXTRA]) + 0.03     # clearance needed to turn on the spot
HUB = (-1.20, 0.0)
HOME = (round((SC.ROOM['x0'] + SC.ROOM['x1']) / 2, 3), round((SC.ROOM['y0'] + SC.ROOM['y1']) / 2, 3))   # the middle of the room
                                            # (2026-11-18, user: every script starts the robot there; it was the world origin at the table end)
OUT = os.environ.get('MM_STATIONS') or os.path.join(RP.scene_dir('scene_v1'), 'stations_easymech.json' if G.LAYOUT == 'prototype_mono_easymech' else 'stations.json')   # MM_STATIONS: a test set


def obstacles():
    """Furniture footprints + walls as axis-aligned boxes (x0, x1, y0, y1)."""
    boxes = {}
    for name, (pkg, (cx, cy), yaw, zb) in SC.FURNITURE.items():
        if SA.FURNITURE[pkg]['role'] == 'basket':
            continue                                            # on the table
        sx, sy, _ = (v / 1000 for v in SA.FURNITURE[pkg]['size'])
        if abs(abs(yaw) - 90.0) < 1:
            sx, sy = sy, sx
        boxes[name] = (cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2)
    R, big = SC.ROOM, 10.0
    boxes['wall_table'] = (R['x1'], R['x1'] + big, -big, big)
    boxes['wall_racks'] = (-big, big, R['y1'], R['y1'] + big)
    boxes['wall_shelves'] = (-big, big, R['y0'] - big, R['y0'])
    boxes['open_side'] = (R['x0'] - big, R['x0'], -big, big)    # stay inside the room
    return boxes


OBST = obstacles()


def footprint(x, y, yaw_deg, margin=MARGIN):
    """World box of the robot outline at a heading that is a multiple of 90 deg (with FOOT_EXTRA: a list of boxes, the
    body first)."""
    c, s = round(math.cos(math.radians(yaw_deg))), round(math.sin(math.radians(yaw_deg)))
    def wbox(u0, u1, v0, v1):
        pts = [(x + c * u - s * v, y + s * u + c * v) for u in (u0, u1) for v in (v0, v1)]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        return min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin
    body = wbox(-FOOT['back'], FOOT['front'], -FOOT['side'], FOOT['side'])
    return [body] + [wbox(*e) for e in FOOT_EXTRA] if FOOT_EXTRA else body


def hits(box):
    """Obstacles a box (x0, x1, y0, y1) or a list of boxes (footprint() with FOOT_EXTRA) overlaps."""
    if isinstance(box, list):
        return sorted({n for b in box for n in hits(b)})
    return [n for n, (a0, a1, b0, b1) in OBST.items() if box[0] < a1 and a0 < box[1] and box[2] < b1 and b0 < box[3]]


def clearance(x, y):
    """Distance from a point to the nearest obstacle."""
    return min(math.hypot(max(a0 - x, 0, x - a1), max(b0 - y, 0, y - b1)) for a0, a1, b0, b1 in OBST.values())


def line_clear(p, q, yaw_deg=None, step=0.02, skip_start=False):
    """Straight move p -> q: with a fixed heading (yaw_deg) the footprint must stay clear; with yaw_deg None the robot may
    turn on the way, so every point needs TURN_R all round."""
    n = max(1, int(math.dist(p, q) / step))
    for k in range(1 if skip_start else 0, n + 1):         # skip_start: p is a station, already accepted
        x, y = p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n
        if (yaw_deg is None and clearance(x, y) < TURN_R) or (yaw_deg is not None and hits(footprint(x, y, yaw_deg))):
            return False
    return True


COMFORT_R = 0.20     # m: preferred wrist-pan axis distance from the shoulder at the grasp (0.155 folded .. 0.26 stretched)


def _env(bx, by, heading_deg, skip_pkg):
    """Furniture + every OTHER task product where it rests, in the base frame of a stop at (bx, by, heading): what the
    pick planner checks against (fillers keep >= scene.TASK_GAP from task products, so they are left out)."""
    furn = G.CO().boxes_to_base(SC.furniture_boxes(), (bx, by), math.radians(heading_deg), margin=0.005)
    prods = []
    surf = {sf[0]: sf for sf in SC._surfaces()}
    for pkg, (z, x, y, hd) in SC.REST.items():
        if pkg == skip_pkg:
            continue
        sx, sy, sz = (v / 1000 for v in SA.size(pkg)); w = max(sx, sy)
        if y is None:                                  # shelf task product: 40 mm in from the board's front (scene.build)
            front = surf[SC.TASK_BOARD[pkg]][3]
            y = front + (0.04 + G.dims(pkg)[1] / 2) * (1 if hd == 90.0 else -1)
        prods.append((pkg, (x, y, z + sz / 2), (w, w, sz)))
    return furn + G.CO().boxes_to_base(prods, (bx, by), math.radians(heading_deg))


def base_for(pkg, centre, surface, heading_deg, front_dist, dz, entry=None):
    """Base pose (x, y, yaw) from which the arm picks the product at `centre` (world). Every candidate stop must keep the
    robot's outline clear and reach the grasp (approach, grasp, lift) without touching the robot; of those, the stop
    with the most comfortable arm (wrist-pan axis closest to COMFORT_R from the shoulder) whose grasp poses also clear
    the furniture and the other task products wins (2026-11-24: the closest stop folded the forearm into the board above
    / stretched the arm to 0.64 m once the shoulder moved forward). front_dist: furniture front edge -> product centre."""
    narrow, deep, h = G.dims(pkg); gz, fz = G.grip_heights(surface, h)
    c, s = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    jaw = min(0.045, narrow / 2 + 0.015)
    sx_, sy_ = K.SHOULDER['left']
    emax = G.entry_max(pkg) if h > G.TOP_H else 0
    angles = [entry] if entry is not None else (list(range(-emax, emax + 1, 5)) if emax else [0])   # entry: force one (tests)
    cands = []                       # kinematics only here (fast); the collision checks run below, best stop first
    for d in np.arange(0.28, 0.95, 0.01):
        if d - front_dist < G.FRONT_MIN:
            continue
        for b in (0.0, 0.02, -0.02, 0.05, -0.05, 0.10, -0.10, 0.15, -0.15, 0.20, -0.20, 0.25, -0.25, 0.30, -0.30):
            bx, by = centre[0] - c * d + s * b, centre[1] - s * d - c * b
            if hits(footprint(bx, by, heading_deg)):
                continue
            if h <= G.TOP_H:
                opts = [(G.top_poses((d, b), yaw, fz, 0.025), 'top', 0) for yaw in (0.0, math.pi)]
            else:                       # also entering at an angle (2026-11-24): the hand's heading off straight in
                opts = [(G.side_poses((d, b), math.radians(a), deep, gz, dz), 'side', a) for a in angles]
            for P, kind, ang in opts:
                e = G._ok(P)
                if not e:
                    continue
                if ang and not _line_ok(P, e, d - front_dist):
                    continue
                wx, wy = P[1][0] - (0.04 + 0.215 * math.cos(P[1][4])) * math.cos(P[1][3]), P[1][1] - (0.04 + 0.215 * math.cos(P[1][4])) * math.sin(P[1][3])
                r = math.hypot(wx - sx_, wy - sy_)
                # straight in preferred: 3 mm of comfort per deg off straight
                cands.append((abs(r - COMFORT_R) + 0.003 * abs(ang), float(d), b, bx, by, kind, P, e, ang))
    for score, d, b, bx, by, kind, P, e, ang in sorted(cands, key=lambda t: t[0]):
        if not G._clear(P, e):                          # the arm clear of the robot itself
            continue
        env = _env(bx, by, heading_deg, pkg)
        # from above, the grasp pose has the fingertips 1 mm over the board the product stands on (inside the furniture
        # margin): its approach and lift-off poses are checked, the grasp is straight down between them
        chk_poses = (P[0], P[2]) if kind == 'top' else P
        if all(not G._CHK[0].check({**K.ik('left', *p_, elbow=e), 'jaw': jaw}, env) for p_ in chk_poses):
            return dict(x=round(bx, 3), y=round(by, 3), yaw=heading_deg, grasp=kind, reach=round(d, 3), offset=b, entry=ang)
    return None


def _line_ok(P, e, front):
    """Angled entry: the straight moves have IK all along (Isaac 2026-11-24: a pose-only check passed a station whose
    insertion line left the workspace): approach -> grasp -> lift, and the hand backed out along its heading to 0.10 m
    before the furniture front (`front`, base-frame x of the shelf front; pick_place's ready spot is there or nearer)."""
    a, b, up = P
    u = np.array([math.cos(a[3]), math.sin(a[3])])
    pts = [tuple(np.array(a[:3]) + (np.array(b[:3]) - np.array(a[:3])) * t) for t in np.linspace(0, 1, 6)]
    pts += [(b[0], b[1], b[2] + (up[2] - b[2]) * t) for t in np.linspace(0, 1, 3)]
    t = 0.0
    while True:
        p_ = np.array(a[:2]) - u * t
        if p_[0] < 0.12: break
        pts.append((p_[0], p_[1], up[2])); t += 0.02
        if p_[0] < front - 0.10: break
    return all(K.ik('left', x, y, z, a[3], a[4], elbow=e) for x, y, z in pts)


def approach_for(st):
    """Nearest point behind / beside the station with TURN_R clear all round, reachable straight from it."""
    c, s = math.cos(math.radians(st['yaw'])), math.sin(math.radians(st['yaw']))
    best = None
    for t in np.arange(0.0, 0.85, 0.05):
        for l in (0.0, 0.1, -0.1, 0.2, -0.2, 0.3, -0.3, 0.4, -0.4, 0.5, -0.5):
            p = (st['x'] - c * t - s * l, st['y'] - s * t + c * l)
            if clearance(*p) >= TURN_R and line_clear((st['x'], st['y']), p, st['yaw'], skip_start=True):
                cost = t + abs(l)
                if best is None or cost < best[0]:
                    best = (cost, p)
    return None if best is None else [round(best[1][0], 3), round(best[1][1], 3)]


def compute():
    st = {'home': dict(x=HOME[0], y=HOME[1], yaw=0.0, product=None, board='start', note='start pose: the middle of the room, facing the table')}
    surf = {sf[0]: sf for sf in SC._surfaces()}
    for key, zt, (u0, u1), front, hd, clr, dyn in SC._surfaces():
        if not dyn or key == 'table_back':
            continue
        for a, b, pkg in SC._segments(key, u0, u1):
            u = (a + b) / 2
            if SC.TASK_BOARD.get(pkg) == key:
                u = SC.REST[pkg][1]                               # the task product itself
            deep = G.dims(pkg)[1]
            inset = (0.04 if SC.TASK_BOARD.get(pkg) == key else 0.03) + deep / 2
            centre = (u, front + inset) if hd == 90.0 else (u, front - inset)
            r = base_for(pkg, centre, zt, hd, inset, 0.02)
            name = f'{key}_{pkg.replace("food_", "").replace("processed_", "").replace("beverage_", "").replace("condiment_", "")}'
            st[name] = dict(r or {}, product=pkg, board=key, surface=zt, section=SC.SECTION_NAMES[key.split('_')[0]],
                            target=[round(centre[0], 3), round(centre[1], 3)], task=SC.TASK_BOARD.get(pkg) == key,
                            locations=sorted(l for l, o in SC.LOCATIONS.items() if o['board'] == key
                                             and a - 1e-6 <= (o['u'][0] + o['u'][1]) / 2 <= b + 1e-6))
            if r is None:
                st[name]['note'] = 'NO STATION: not reachable with a clear footprint'
    for pkg, (z, x, y, hd) in SC.REST.items():
        if hd != 0.0:
            continue
        r = base_for(pkg, (x, y), z, 0.0, x - SC.TABLE_EDGE, 0.10)
        st[f'table_{pkg.replace("food_", "").replace("processed_", "").replace("beverage_", "")}'] = dict(
            r or {}, product=pkg, board='table', surface=z, section='table', target=[x, y], task=True,
            locations=[l for p in SC.PRODUCTS.values() if p['package'] == pkg for l in p['locations'] if l.startswith('T1-')])
    for name, s_ in st.items():
        if 'x' in s_:
            s_['approach'] = approach_for(s_)
    return st


def route(st, a, b):
    """Waypoints (x, y, yaw) from station a to station b."""
    A, B = st[a], st[b]
    pa, pb = tuple(A['approach']), tuple(B['approach'])
    pts = [(pa[0], pa[1], A['yaw'])]
    if not line_clear(pa, pb):
        pts.append((HUB[0], HUB[1], B['yaw']))
    pts += [(pb[0], pb[1], B['yaw']), (B['x'], B['y'], B['yaw'])]
    return pts


def load():
    return json.load(open(OUT))['stations']


if __name__ == '__main__':
    st = compute()
    bad = [n for n, s_ in st.items() if 'x' not in s_ or s_.get('approach') is None]
    json.dump(dict(note='scene_v1 robot stations (stations_mono.py); world frame = robot start; yaw deg; approach = turning point',
                   footprint=FOOT, margin=MARGIN, turn_r=round(TURN_R, 3), hub=HUB, stations=st), open(OUT, 'w'), indent=1)
    print(f'{"station":28s} {"x":>7s} {"y":>7s} {"yaw":>5s}  grasp  reach entry  approach           section / product')
    for n, s_ in st.items():
        if 'x' not in s_:
            print(f'{n:28s} {s_.get("note")}'); continue
        print(f'{n:28s} {s_["x"]:7.3f} {s_["y"]:7.3f} {s_["yaw"]:5.0f}  {s_.get("grasp", "-"):5s}  {s_.get("reach", 0):5.2f} {s_.get("entry", 0):+4.0f}  '
              f'{str(s_.get("approach")):18s} {s_.get("section", "")} / {(s_.get("product") or "").replace("food_", "")}{"  (task product)" if s_.get("task") else ""}')
    print(f'hub {HUB} clearance {clearance(*HUB):.2f} (need {TURN_R:.2f}); {len(st)} stations, problems: {bad or "none"} -> {OUT}')
