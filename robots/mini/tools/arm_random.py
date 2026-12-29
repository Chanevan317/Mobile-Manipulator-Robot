"""Random pick test for one assembled mini arm: moves the hand to points picked at random from a GRID in front of the
robot (--random: any random point in front; --random --anywhere: all around the arm) with the gripper closed,
holds, opens the gripper, closes it (like a pick), then goes on to the next point. Reports per joint where it really
got to, the load and the temperature (reports/arm_random_<arm>_<time>.csv), plus the hand's position.
Starts 3 s after you run it (--delay). Ctrl+C stops and holds the arm (torque on). Starts and ends hanging.

SAFETY: every pose AND every move between two poses is checked first on the CAD model (arm + torso + head):
  - the forearm, wrist and hand never come closer than --margin mm (default 10) to the torso, the head or another
    non-neighbouring arm part; the shoulder and upper arm (they turn in place beside the body) 3 mm; parts that already
    sit closer than that when hanging keep 80 % of their hanging gap;
  - no part goes lower than it hangs (so the desk / stand under a hanging arm is never hit), and the forearm / wrist /
    hand reach at most 120 mm behind the torso's back face (enough for the shoulder back to -20);
  - forearm roll and wrist pitch are checked with both directions (the model's sign for them is not measured), and so
    is the wrist pan on the left arm;
  - joint targets stay 5 deg inside the tested ranges; the gripper is closed while moving, and its open position
    (--open) is checked at each point too.
Things the model does not know about (cables, the stand, people, objects near the arm) are NOT checked: keep the space
around the arm clear.

    python tools/arm_random.py --port /dev/ttyACM0 --arm right                 # 10 random points (planning ~15 s)
    python tools/arm_random.py --port /dev/ttyACM0 --arm right --count 30 --seed 7
    python tools/arm_random.py --list --count 10                               # plan + print the poses, no arm needed
    python tools/arm_random.py --list --seed 7 --save plan.json                # then: python sim/view_mini.py --play plan.json
    python tools/arm_random.py --port /dev/ttyACM0 --arm right --min_z -150    # nothing lower than 150 mm under the shoulder
Same --seed = same poses (each run picks a new seed otherwise and prints it).
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import itertools, math, os, random, sys, time
from multiprocessing import Pool
import numpy as np
import arm_common as AC

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, 'checks'))

EDGE = 5.0              # degrees kept inside each tested joint range
NEAR = 3.0              # mm: clearance for the shoulder / upper arm parts to the torso (they turn in place)
BEHIND = 120.0          # mm: forearm / wrist / hand may reach this far behind the torso's back face (stand, cables there)
# where the points go by default (hand = TCP, 15 mm above the fingertips; mm from the shoulder axis): in front of the robot,
# up to 10 cm over the shoulder, from 10 cm past the shoulder toward the body's centre line (81 mm) to 25 cm out
AREA = dict(fwd=(150.0, 500.0), side=(-100.0, 250.0), up=(-400.0, 100.0))
# GRID (default): every combination of these (mm from the shoulder axis; out = away from the body); the joint angles of
# each point are solved once (forearm roll and wrist pitch held at 0: their direction on the real arm is not measured,
# so the point is the same whichever way they turn), hand as close to pointing down as it can, then collision-checked
GRID = dict(fwd=(250.0, 310.0, 370.0), out=(0.0, 80.0, 160.0), up=(-260.0, -180.0, -100.0, -20.0))
STEP = 8.0              # path check: one sample per STEP degrees of the biggest joint move
CHAIN_IDX = {'torso': 0, 'head': 0, 'shoulder': 1, 'upper_arm': 2, 'forearm': 3, 'forearm_lower': 4, 'wrist': 5, 'hand': 6}
M = None                # the model, built once per process (fork shares it)


def _extra(ap):
    ap.add_argument('--count', type=int, default=10, help='number of random poses (default 10)')
    ap.add_argument('--seed', type=int, help='random seed (default: new each run, printed)')
    ap.add_argument('--margin', type=float, default=10.0, help='clearance to the body / other arm parts, mm (default 10)')
    ap.add_argument('--min_z', type=float, help='lowest allowed point of the arm, mm from the shoulder axis (+ = up); '
                    'default: as low as the hanging arm')
    ap.add_argument('--open', type=float, default=40.0, help='gripper opening at each point, crank degrees (default 40, max 42)')
    ap.add_argument('--grip_hold', type=float, default=0.5, help='seconds after opening / closing (default 0.5)')
    ap.add_argument('--random', action='store_true', help='random points (in the AREA) instead of the GRID')
    ap.add_argument('--anywhere', action='store_true', help='points all around the arm (default: in FRONT of the robot, see AREA)')
    ap.add_argument('--save', help='also write the planned steps to this JSON file (for sim/view_mini.py --play)')
    ap.add_argument('--jobs', type=int, default=os.cpu_count(), help='CPU processes for the checks')


class Model:
    def __init__(self, margin, behind=BEHIND):
        self.behind = behind
        import arm_cad as A
        import check_arm as C
        from lib import xf, T
        from stlio import read_stl
        import manifold3d as m3
        from lib import M as Man
        self.A, self.C = A, C
        P = A.build(); self.F = A.frames()
        P.update(C.torso_meshes())
        # head at its zero pose (mini.urdf: head_pan at torso (56, 0, 178) mm, head_tilt +27 mm)
        for f, z in (('neck__neck', 178.0), ('neck__tilt_servo', 178.0), ('head__camera_fork', 205.0), ('head__gemini2', 205.0)):
            t = read_stl(os.path.join(HERE, 'meshes', f + '.stl')) * 1000.0
            u, inv = np.unique(np.round(t.reshape(-1, 3), 4), axis=0, return_inverse=True); Fc = inv.reshape(-1, 3)
            Fc = Fc[(Fc[:, 0] != Fc[:, 1]) & (Fc[:, 1] != Fc[:, 2]) & (Fc[:, 0] != Fc[:, 2])]
            s = Man(m3.Mesh(vert_properties=u.astype(np.float32), tri_verts=Fc.astype(np.uint32)))
            P[('torso', 'H_' + f)] = dict(solid=xf(s, T(56.0, 0.0, z)), kind='torso')   # head: fixed, like the torso
        self.P = P
        self.arm = [k for k in P if k[0] not in ('torso', 'head')]
        idx = lambda k: CHAIN_IDX.get(k[0], 7)
        pairs = [(a, b) for a, b in itertools.combinations(list(P), 2)
                 if a[0] != b[0] and (a in self.arm or b in self.arm) and abs(idx(a) - idx(b)) >= 2
                 and not (idx(a) == 7 and idx(b) == 7)]
        # required gap per pair: the margin, or 80 % of the gap it already has hanging (designed-close parts)
        # shoulder / upper arm (which turn in place beside the body, small position error) only NEAR mm from the torso
        W = self.world({})
        self.need = {}
        for a, b in pairs:
            m = margin if max(idx(a), idx(b)) >= 3 else min(margin, NEAR)
            g = W[a].min_gap(W[b], m)
            self.need[(a, b)] = m if g >= m else (0.8 * g if g > 0.5 else 0.0)
        bb = {k: W[k].bounding_box() for k in self.arm}
        self.floor = min(b[2] for b in bb.values())                       # lowest point of the hanging arm
        sh = [W[k].bounding_box() for k in P if k[0] == 'torso' and k[1] == 'T_shell'][0]
        self.back = sh[0]                                                 # torso back face (x)
        self.sh = np.array([A.SHX, A.SHY, A.SHZ])

    def world(self, q):
        return self.C.world(self.P, q, self.F)

    def problems(self, q, floor):
        """[] if the model pose q (check_arm joint names) is clear, else a list of reasons"""
        W = self.world(q)
        bb = {k: W[k].bounding_box() for k in W}
        out = []
        for k in self.arm:
            if bb[k][2] < floor - 0.5: out.append(f'{k[1]} too low'); break
            if k[0] not in ('shoulder', 'upper_arm') and bb[k][0] < self.back - self.behind:
                out.append(f'{k[1]} behind the torso'); break
        for (a, b), need in self.need.items():
            A_, B_ = bb[a], bb[b]
            if any(A_[i] > B_[i + 3] + need or B_[i] > A_[i + 3] + need for i in range(3)): continue
            if need > 0:
                g = W[a].min_gap(W[b], need)
                if g < need: out.append(f'{a[1]} - {b[1]} {g:.1f} mm'); break
            elif (W[a] ^ W[b]).volume() > 0.5: out.append(f'{a[1]} x {b[1]}'); break
        return out

    def tcp(self, q):
        Wf = self.C.link_frames(q)
        p = Wf['hand'] @ np.array([0.0, 0.0, self.A.TCP_Z, 1.0])
        return p[:3] - self.sh

    def finger_dir(self, q):
        """unit vector from the hand toward the fingertips"""
        return self.C.link_frames(q)['hand'][:3, :3] @ np.array([0.0, 0.0, -1.0])


def to_model(p, signs):
    """physical joint degrees (arm_common names) -> check_arm joint names, for one sign choice (froll, wpitch, wpan)"""
    sf, sp, sw = signs
    return dict(shoulder_pitch=-p.get('up', 0.0), shoulder_roll=p.get('out', 0.0), elbow=-p.get('bend', 0.0),
                forearm_roll=sf * p.get('froll', 0.0), wrist_pitch=sp * p.get('wpitch', 0.0),
                wrist_pan=sw * p.get('wpan', 0.0), jaw=p.get('grip', 0.0))


def _init(margin):
    global M
    if M is None: M = Model(margin)


def _check(job):
    p, signs_list, floor = job
    for sg in signs_list:
        pr = M.problems(to_model(p, sg), floor)
        if pr: return pr
    return []


def in_area(t):
    x, y, z = t
    return AREA['fwd'][0] <= x <= AREA['fwd'][1] and AREA['side'][0] <= y <= AREA['side'][1] and AREA['up'][0] <= z <= AREA['up'][1]


def lerp(a, b, f):
    return {j: a.get(j, 0.0) + (b.get(j, 0.0) - a.get(j, 0.0)) * f for j in AC.ORDER}


def solve(M, target, rng):
    """joint angles (physical words) putting the hand on target (mm from the shoulder), froll = wpitch = 0, or None"""
    from scipy.optimize import least_squares
    J = ('up', 'out', 'bend', 'wpan')
    lo = [max(AC.JOINTS[j][3][0] + EDGE, AC.MIN_UP if j == 'up' else -999) for j in J]; hi = [AC.JOINTS[j][3][1] - EDGE for j in J]
    sg = (1.0, 1.0, -1.0)
    def pose(v): return dict(zip(J, v), froll=0.0, wpitch=0.0, grip=0.0)
    def res(v):
        q = to_model(pose(v), sg)
        down = 1.0 - M.finger_dir(q) @ np.array([0.0, 0.0, -1.0])
        return np.r_[M.tcp(q) - target, 2.0 * down]           # mm; pointing down: a weak wish, the position comes first
    best = None
    for k in range(12):
        v0 = [rng.uniform(l, h) for l, h in zip(lo, hi)]
        r = least_squares(res, v0, bounds=(lo, hi), x_scale=10.0)
        err = np.linalg.norm(M.tcp(to_model(pose(r.x), sg)) - target)
        if err < 3.0 and (best is None or r.cost < best[0]): best = (r.cost, r.x)
    return None if best is None else {j: round(float(v), 1) for j, v in pose(best[1]).items()}


def grid_poses(a, M, signs, floor, pool):
    rng = random.Random(1)
    pts = [np.array([x, y, z]) for x in GRID['fwd'] for y in GRID['out'] for z in GRID['up']]
    print(f'grid: solving {len(pts)} points ...', flush=True)
    sols = [(i, t, solve(M, t, rng)) for i, t in enumerate(pts)]
    sols = [(i, t, p) for i, t, p in sols if p]
    ok = pool.map(_check, [(p, signs, floor) for i, t, p in sols] + [(dict(p, grip=a.open), signs, floor) for i, t, p in sols])
    n = len(sols)
    G = [(i, t, p) for k, (i, t, p) in enumerate(sols) if not ok[k] and not ok[n + k]]
    print(f'grid: {len(G)} of {len(pts)} points reachable and clear (out of reach: {len(pts) - n}, blocked: {n - len(G)})')
    return G


def plan(a):
    global M
    seed = a.seed if a.seed is not None else random.randrange(100000)
    rng = random.Random(seed)
    print(f'planning {a.count} random poses (seed {seed}): building the model ...', flush=True)
    M = Model(a.margin)
    floor = M.floor if a.min_z is None else max(M.floor, a.min_z + M.sh[2])
    signs = [(sf, sp, -1.0) for sf in (1, -1) for sp in (1, -1)] if a.arm == 'right' else \
            [(sf, sp, sw) for sf in (1, -1) for sp in (1, -1) for sw in (1, -1)]
    rng_of = {j: (lo + EDGE, hi - EDGE) for j, (_, _, _, (lo, hi)) in AC.JOINTS.items()}
    rng_of['up'] = (max(rng_of['up'][0], AC.MIN_UP), rng_of['up'][1])     # never back (table behind)
    poses, cur, tries, t0 = [], {}, 0, time.time()
    labels = []
    with Pool(a.jobs, initializer=_init, initargs=(a.margin,)) as pool:
        def path_ok(p0, p1):
            span = max(abs(p1.get(j, 0.0) - p0.get(j, 0.0)) for j in AC.ORDER)
            n = max(2, int(math.ceil(span / STEP)))
            res = pool.map(_check, [(lerp(p0, p1, k / n), signs, floor) for k in range(1, n + 1)])
            return next((r for r in res if r), [])
        G = grid_poses(a, M, signs, floor, pool) if not a.random else None
        a.grid = G
        while G is not None and len(poses) < a.count:
            tries += 1
            if tries > 50 * a.count: sys.exit(f'only {len(poses)} moves found between grid points')
            i, t, p = rng.choice(G)
            if labels and labels[-1] == i: continue                      # not the same point twice in a row
            if path_ok(cur, p): continue
            if len(poses) == a.count - 1 and path_ok(p, {}): continue
            poses.append(p); labels.append(i); cur = p
            print(f'  point {len(poses):2d}: grid g{i}  hand {t[0]:+5.0f} fwd {t[1]:+5.0f} out {t[2]:+5.0f} up mm', flush=True)
        while G is None and len(poses) < a.count:
            tries += 1
            if tries > 4000 * a.count: sys.exit(f'only {len(poses)} clear poses found in {tries} tries: lower --margin or --min_z')
            p = {j: round(rng.uniform(*rng_of[j]), 1) for j in AC.ORDER}
            p['grip'] = 0.0                                      # closed while moving
            if not a.anywhere and not all(in_area(M.tcp(to_model(p, sg))) for sg in signs): continue   # any wrist direction
            if _check((p, signs, floor)): continue               # the pose itself (cheap reject first)
            if _check((dict(p, grip=a.open), signs, floor)): continue   # with the gripper open
            if path_ok(cur, p): continue                         # the move there
            if len(poses) == a.count - 1 and path_ok(p, {}): continue   # the last one must get back to hang
            poses.append(p); cur = p
            x, y, z = M.tcp(to_model(p, signs[0]))
            print(f'  point {len(poses):2d}: hand {x:+5.0f} fwd {y:+5.0f} out {z:+5.0f} up mm   ({tries} tries, {time.time() - t0:.0f} s)', flush=True)
    steps = [('hang (zero pose)', {})]
    for i, p in enumerate(poses):
        x, y, z = M.tcp(to_model(p, signs[0]))
        tag = f'g{labels[i]}' if labels else f'point {i + 1}'
        steps.append((f'{tag}: hand {x:+.0f} fwd {y:+.0f} out {z:+.0f} up', p))
        steps.append((f'{tag}: open', dict(p, grip=a.open), a.grip_hold))
        steps.append((f'{tag}: close', p, a.grip_hold))
    steps.append(('hang (zero pose)', {}))
    return steps


if __name__ == '__main__':
    a = AC.args(__doc__, _extra, both=False)     # one arm at a time
    if not 0 <= a.open <= 42: sys.exit('--open: 0 .. 42')
    if not a.list and not a.port:
        sys.exit('--port is needed (e.g. /dev/ttyACM0), or --list')
    steps = plan(a)
    if a.save:
        import json
        json.dump(dict(arm=a.arm, steps=[[st[0], st[1], st[2] if len(st) > 2 else a.hold] for st in steps],
                       grid=[[f'g{i}', p] for i, t, p in (a.grid or [])]),
                  open(a.save, 'w'), indent=1)
        print('plan saved:', a.save, ' (watch it: python sim/view_mini.py --play', a.save + ')')
    AC.run_steps(steps, a, 'arm_random')
