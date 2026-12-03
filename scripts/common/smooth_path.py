"""TOPP-RA blending for the mono plans (mono-arm experiment): runs of joint moves / straight lines between two jaw
actions become ONE time-optimal trajectory that passes through every waypoint without stopping. Straight lines (the
hand approaching or leaving a product) are timed the same way but stop at both ends: blending the lift out of the tote
into the fold cut the corner and the carried product hit the robot (offline check).

How: every step of a run is turned into dense joint-space waypoints (joint moves: straight in joint space; lines: IK
every few mm, so the TCP still follows the line), a cubic spline goes through all of them, and TOPP-RA finds the fastest
timing within each joint's speed limit (SPEED x the URDF velocity) and an acceleration limit (speed / RAMP). It slows
down by itself at the corners between steps. Steps with an explicit duration (the slow 80 mm shelf insertions) and the
jaw actions stay as they are.

    plan = expand(steps, start_q, vmax)  -> list of ('traj', label, Q (N x 6)) / original steps
    run(task, steps, ...)                  executes it in Isaac (mono_poses.run's arguments)

Needs `pip install toppra` (0.6.x).
"""
import numpy as np
import scara_ik as K

KEYS = ('lift', 'shoulder_pan', 'elbow_pan', 'wrist_pan', 'wrist_pitch', 'wrist_roll')
DQ, DZ, DX = 0.02, 0.004, 0.004          # waypoint spacing: rad per joint, m of lift, m of TCP along a line
SPEED = 0.88                             # fraction of the URDF speed limits (as Task.joint_move)
RAMP = 0.3                               # s: accel limit = speed limit / RAMP (as the 'trap' profile)
CARRY = dict(speed=0.5, ramp=1.0)        # optional (expand(carry=CARRY)): swings while a product is held (after a 'grasp...' jaw
                                         # step until the next open) at half speed, 1 s ramps; lines keep full speed. Not used by
                                         # default: in Isaac the 150 g product moved 2.2 / 2.5 mm in the jaws either way
CTRL_HZ = 60


def _vec(q):
    return np.array([q[k] for k in KEYS], float)


def _dense(a, b):
    """Points from a to b (excluding a), straight in joint space, each joint <= DQ (lift <= DZ) per step."""
    d = np.abs(b - a); n = int(max(1, np.ceil(max(d[0] / DZ, np.max(d[1:]) / DQ))))
    return [a + (b - a) * (i / n) for i in range(1, n + 1)]


def _line_points(cur, tgt):
    x, y, z, yaw, pitch, e = tgt[:6]; a = K.fk('left', dict(zip(KEYS, cur)))
    L = float(np.linalg.norm(np.array([x, y, z]) - np.array(a[:3])))
    n = int(max(2, np.ceil(L / DX))); out = []
    for i in range(1, n + 1):
        u = i / n
        q = K.ik('left', a[0] + (x - a[0]) * u, a[1] + (y - a[1]) * u, a[2] + (z - a[2]) * u, yaw, pitch, elbow=e)
        if q is None:
            raise RuntimeError(f'no IK on the line at u={u:.2f}')
        out.append(_vec(q))
    return out


def time_path(W, vmax, speed=SPEED, ramp=RAMP):
    """TOPP-RA through the waypoints W (N x 6). vmax: 6 speed limits (lift m/s, joints rad/s); speed: fraction of
    them; ramp: s to full speed (accel limit = speed / ramp). Returns Q at CTRL_HZ."""
    import toppra as ta, toppra.constraint as tc, toppra.algorithm as algo
    W = np.asarray(W, float)
    keep = [0] + [i for i in range(1, len(W)) if np.max(np.abs(W[i] - W[i - 1])) > 1e-7]
    W = W[keep]
    if len(W) < 2:
        return W
    if len(W) == 2:                                   # a spline needs 3 points
        W = np.array([W[0], (W[0] + W[1]) / 2, W[1]])
    ss = np.linspace(0.0, 1.0, len(W))
    path = ta.SplineInterpolator(ss, W)
    v = speed * np.asarray(vmax, float); acc = v / ramp
    inst = algo.TOPPRA([tc.JointVelocityConstraint(np.stack([-v, v], 1)), tc.JointAccelerationConstraint(np.stack([-acc, acc], 1))],
                       path, gridpoints=np.linspace(0, 1, min(2000, 4 * len(W))), parametrizer='ParametrizeConstAccel')
    tr = inst.compute_trajectory(0.0, 0.0)
    if tr is None:
        raise RuntimeError('TOPP-RA found no timing')
    t = np.arange(1, int(np.ceil(tr.duration * CTRL_HZ)) + 1) / CTRL_HZ
    return tr(np.minimum(t, tr.duration))


def expand(steps, start, vmax, carry=None):
    """Turn a mono plan into blended trajectories. start: dict of KEYS. carry: dict(speed, ramp) used while a product
    is held (e.g. CARRY; None = full speed throughout). Returns (plan, end vector). The waypoints are the same either
    way: carry only changes the timing, so the offline collision checks still hold."""
    cur = _vec(start); plan = []; run, labels = [cur], []; held = False

    def flush(line=False):
        nonlocal run, labels
        if len(run) > 1:
            lim = carry if (carry and held and not line) else dict(speed=SPEED, ramp=RAMP)     # only the swings slow down
            plan.append(('traj', ' + '.join(labels), time_path(run, vmax, **lim)))
        run, labels = [cur], []
    for st in steps:
        kind, label, tgt = st
        if kind == 'jaw':
            flush(); plan.append(st); held = label.startswith('grasp'); continue
        if kind == 'line' and len(tgt) > 6:        # the timed (slow) lines: as before
            flush(); plan.append(st)
            if kind == 'line':
                cur = _line_points(cur, tgt)[-1]; run = [cur]
            continue
        if kind == 'joint':
            b = cur.copy()
            for k, v in tgt.items(): b[KEYS.index(k)] = v
            pts = _dense(cur, b)
        else:                                    # straight lines (approach / leave a product): own run, stop at both ends
            flush(); pts = _line_points(cur, tgt); run += pts; labels.append(label); cur = pts[-1]; flush(line=True)
            continue
        run += pts; labels.append(label); cur = pts[-1]
    flush()
    return plan, cur


def vmax_of(task):
    return [task.vmax[task.idx['lift']]] + [task.vmax[task.idx[f'left_{k}']] for k in KEYS[1:]]


def play(task, Q):
    """Send a blended trajectory tick by tick, then settle."""
    for q in Q:
        task.set_arm('left', dict(zip(KEYS, q))); task.step_once()
    task.settle(timeout=3.0)


def run(task, steps, jaw_cmd, jaw_wait, on_jaw=None):
    """Execute a plan in Isaac (proto_task.Task): blended runs tick by tick, the rest as mono_poses.run does."""
    plan, _ = expand(steps, task.arm_now('left'), vmax_of(task))
    for kind, label, tgt in plan:
        if kind == 'traj':
            play(task, tgt)
        elif kind == 'jaw':
            task.jaw('left', jaw_cmd[tgt], 1.0 if tgt == 2 else jaw_wait)
            if on_jaw: on_jaw(label)
        else:
            a = K.fk('left', task.arm_now('left'))
            task.cart_move('left', np.array([a[0], a[1], a[2], tgt[3], tgt[4]]), np.array(tgt[:5]), tgt[5], tgt[6])


# ---------------------------------------------------------------------------------------------------------------------
# Blending for the scene_v1 pick / place (pick_place_mono.py, 2026-12-03, user: "planned moves are slow and not very
# natural"): the moves between two jaw actions are queued and run as ONE TOPP-RA trajectory, without stopping and
# settling at every waypoint. Straight hand lines keep their old TCP speed cap (proto_task.TCP_SPEED) and stay straight
# (IK every DX); joint moves keep their straight joint-space path. Before running, the timed trajectory is checked
# offline (collide.Checker) every CHECK_EVERY ticks; a contact that the unblended path does not have at the same spot
# makes the run fall back to the old one-move-at-a-time execution.

CHECK_EVERY = 4                          # ticks between offline checks of a blended run (~21 ms per check)


def _chord(W):
    """Path parameter 0..1 spaced by joint-space distance (lift scaled like a joint): a uniform parameter over unevenly
    spaced points (joint steps of DQ, line steps of DX) makes the spline wobble between them."""
    d = np.maximum(np.abs(np.diff(W[:, 0])) / DZ, np.max(np.abs(np.diff(W[:, 1:], axis=0)), 1) / DQ)
    s = np.concatenate([[0.0], np.cumsum(np.maximum(d, 1e-6))])
    return s / s[-1]


def time_path_var(W, vmax, fac, cap, X, speed=SPEED, ramp=RAMP):
    """TOPP-RA through W (N x 6) with a speed that varies along the path: joint limits x fac[i] (N), and the TCP
    (X, N x 3) at most cap[i] m/s (inf = no cap). Returns Q at CTRL_HZ."""
    import toppra as ta, toppra.constraint as tc, toppra.algorithm as algo
    W, fac, cap, X = (np.asarray(v, float) for v in (W, fac, cap, X))
    keep = [0] + [i for i in range(1, len(W)) if np.max(np.abs(W[i] - W[i - 1])) > 1e-7]
    W, fac, cap, X = W[keep], fac[keep], cap[keep], X[keep]
    if len(W) < 2:
        return W
    if len(W) == 2:
        W = np.array([W[0], (W[0] + W[1]) / 2, W[1]]); X = np.array([X[0], (X[0] + X[1]) / 2, X[1]])
        fac = np.array([fac[0], min(fac), fac[1]]); cap = np.array([cap[0], min(cap), cap[1]])
    ss = _chord(W)
    path = ta.SplineInterpolator(ss, W)
    dxds = np.linalg.norm(np.diff(X, axis=0), axis=1) / np.diff(ss)            # TCP metres per unit of s, per segment
    seg_cap = np.minimum(cap[:-1], cap[1:]); seg_fac = np.minimum(fac[:-1], fac[1:])
    v0 = speed * np.asarray(vmax, float)

    def vlim(s):
        i = int(min(len(ss) - 2, max(0, np.searchsorted(ss, s, 'right') - 1)))
        v = v0 * seg_fac[i]
        if np.isfinite(seg_cap[i]) and dxds[i] > 1e-9:                     # TCP cap -> path speed cap -> per joint
            v = np.minimum(v, seg_cap[i] / dxds[i] * np.abs(path(s, 1)) + 1e-6)
        return np.stack([-v, v], 1)
    acc = v0 / ramp
    inst = algo.TOPPRA([tc.JointVelocityConstraintVarying(vlim), tc.JointAccelerationConstraint(np.stack([-acc, acc], 1))],
                       path, gridpoints=np.linspace(0, 1, min(3000, 4 * len(W))), parametrizer='ParametrizeConstAccel')
    tr = inst.compute_trajectory(0.0, 0.0)
    if tr is None:
        raise RuntimeError('TOPP-RA found no timing')
    t = np.arange(1, int(np.ceil(tr.duration * CTRL_HZ)) + 1) / CTRL_HZ
    return tr(np.minimum(t, tr.duration))


class Blender:
    """Queue joint moves / straight lines / marks, then flush() them as one blended trajectory.

        BL.joint(q, fac=0.8)            straight joint-space move (dict of KEYS; fac: fraction of the usual speed)
        BL.line(a, b, elbow)            straight TCP line a -> b (x, y, z, yaw, pitch in the base frame)
        BL.mark(fn)                     call fn() when the arm passes this point (readings / camera shots)
        BL.now()                        where the queued moves end (dict of KEYS)
        BL.flush(env, held, jaw)        run it (call before a jaw action, a timed move or anything reading the robot)
    on=False: every call runs at once, the old way (task.joint_move / task.cart_move)."""

    def __init__(self, task, chk, on=True, tcp_speed=None, log=print):
        self.task, self.chk, self.on, self.log = task, chk, on, log
        self.tcp = 0.20 if tcp_speed is None else tcp_speed       # m/s = proto_task.TCP_SPEED (that module needs Isaac)
        self.steps, self.cur = [], None
        self.shortcut = on
        self.stats = dict(runs=0, blended=0, fallback=0, seconds=0.0, merged=0)

    def now(self):
        if not self.steps:
            self.cur = _vec(self.task.arm_now('left'))
        return dict(zip(KEYS, map(float, self.cur)))

    def joint(self, q, fac=1.0, label='joint'):
        if not self.on:
            return self._old_joint(q, fac)
        self.now(); b = self.cur.copy()
        for k, v in q.items():
            if k in KEYS: b[KEYS.index(k)] = v
        self.steps.append(dict(kind='joint', q={k: v for k, v in q.items() if k in KEYS}, fac=fac, label=label,
                               pts=_dense(self.cur, b)))
        self.cur = b

    def line(self, a, b, elbow, label='line'):
        if not self.on:
            return self.task.cart_move('left', a, b, elbow)
        self.now()
        pts = _line_points(self.cur, (*b[:5], elbow))
        self.steps.append(dict(kind='line', a=a, b=b, elbow=elbow, label=label, pts=pts)); self.cur = pts[-1]

    def mark(self, fn):
        if not self.on or not self.steps:
            return fn()
        self.steps.append(dict(kind='mark', fn=fn))

    def _old_joint(self, q, fac):
        T = self.task
        if fac >= 1.0:
            return T.joint_move('left', {k: v for k, v in q.items() if k in KEYS})
        v = T.vmax.copy(); T.vmax = v * fac
        try:
            T.joint_move('left', {k: v_ for k, v_ in q.items() if k in KEYS})
        finally:
            T.vmax = v

    def _old(self, steps):
        for s in steps:
            if s['kind'] == 'joint': self._old_joint(s['q'], s['fac'])
            elif s['kind'] == 'line': self.task.cart_move('left', s['a'], s['b'], s['elbow'])
            else: s['fn']()

    def flush(self, env=(), held=None, jaw=0.0):
        steps, self.steps = self.steps, []
        if not steps:
            return
        T = self.task
        if self.shortcut:
            steps = self._shortcut(steps, env, held, jaw)
        W, fac, cap, marks = [_vec(T.arm_now('left'))], [1.0], [np.inf], []
        for s in steps:
            if s['kind'] == 'mark':
                marks.append((len(W) - 1, s['fn'])); continue
            f = s['fac'] if s['kind'] == 'joint' else 1.0; c = self.tcp if s['kind'] == 'line' else np.inf
            if s['kind'] == 'line': cap[-1] = min(cap[-1], c)        # the segment into the line's first point is part of it
            for p in s['pts']:
                W.append(p); fac.append(f); cap.append(c)
        W = np.array(W)
        labels = ' + '.join(s['label'] for s in steps if s['kind'] != 'mark')
        self.stats['runs'] += 1
        moving = [s for s in steps if s['kind'] != 'mark']
        if len(W) < 2 or len(moving) < 2:                 # one move: nothing to blend, keep the tested move
            self._old(steps); return
        try:
            X = np.array([K.fk('left', dict(zip(KEYS, w)))[:3] for w in W])
            Q = time_path_var(W, vmax_of(T), fac, cap, X)
        except Exception as ex:
            self.log(f'      blend "{labels}": no timing ({ex}); one move at a time'); self.stats['fallback'] += 1
            self._old(steps); return
        # offline check of the timed trajectory; a contact also present on the unblended path nearby is not new
        idx = self._progress(Q, W)
        for k in list(range(0, len(Q), CHECK_EVERY)) + [len(Q) - 1]:
            hit = self.chk.check({**dict(zip(KEYS, Q[k])), 'jaw': jaw}, env, held)
            if not hit:
                continue
            ref = set()
            for j in range(max(0, idx[k] - 2), min(len(W), idx[k] + 3)):
                ref |= {h[:2] for h in self.chk.check({**dict(zip(KEYS, W[j])), 'jaw': jaw}, env, held)}
            new = [h for h in hit if h[:2] not in ref]
            if new:
                self.log(f'      blend "{labels}": contact {new[:2]} at {k / CTRL_HZ:.1f} s that the step-by-step path '
                         f'does not have; one move at a time'); self.stats['fallback'] += 1
                self._old(steps); return
        self.stats['blended'] += 1; self.stats['seconds'] += len(Q) / CTRL_HZ
        self.log(f'      blended "{labels}": {len(Q) / CTRL_HZ:.1f} s, no stops')
        mi = 0
        for k, q in enumerate(Q):
            while mi < len(marks) and idx[k] >= marks[mi][0]:
                marks[mi][1](); mi += 1
            T.set_arm('left', dict(zip(KEYS, q))); T.step_once()
        for _, fn in marks[mi:]:
            fn()
        T.settle(timeout=3.0)

    def _shortcut(self, steps, env, held, jaw):
        """Merge runs of joint moves into fewer, straight joint-space moves where the offline check says the merged move
        is clear (e.g. 'lift, then unfold' -> lift WHILE unfolding): fewer corners, all joints moving together, like a
        person. Greedy: from each start, the farthest later target reachable in one clear straight move. Lines and marks
        are never merged across."""
        out, i, q = [], 0, _vec(self.task.arm_now('left'))
        sc = np.array([1.0 / DZ] + [1.0 / DQ] * 5)
        while i < len(steps):
            s = steps[i]
            if s['kind'] != 'joint':
                out.append(s); i += 1
                if s['kind'] == 'line': q = s['pts'][-1]
                continue
            j = i
            while j + 1 < len(steps) and steps[j + 1]['kind'] == 'joint':
                j += 1
            done = i
            for k in range(j, i, -1):                 # farthest first
                tgt = steps[k]['pts'][-1]
                n = int(max(14, np.ceil(np.max(np.abs(tgt - q) * sc) / 3)))   # a check every ~3 waypoint steps (6 deg / 12 mm)
                q0, q1 = ({**dict(zip(KEYS, map(float, v))), 'jaw': jaw} for v in (q, tgt))
                if self.chk.path_clear(q0, q1, env, held, n):
                    f = min(st['fac'] for st in steps[i:k + 1])
                    out.append(dict(kind='joint', q=dict(zip(KEYS, map(float, tgt))), fac=f, pts=_dense(q, tgt),
                                    label=' / '.join(st['label'] for st in steps[i:k + 1])))
                    self.stats['merged'] += k - i; q = tgt; i = k + 1; done = None
                    break
            if done is not None:
                out.append(s); q = s['pts'][-1]; i += 1
        return out

    @staticmethod
    def _progress(Q, W):
        """For each tick of Q, the index of the waypoint of W it has reached (monotonic nearest point)."""
        sc = np.array([1.0 / DZ] + [1.0 / DQ] * 5)
        out, j = [], 0
        for q in Q:
            d = lambda i: float(np.max(np.abs((q - W[i]) * sc)))
            while j + 1 < len(W) and d(j + 1) <= d(j):
                j += 1
            out.append(j)
        return out
