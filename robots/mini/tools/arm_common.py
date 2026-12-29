"""Shared code for the mini arm tests (arm_poses.py, arm_joint_test.py): calibration, smooth moves, readings, report.

NEEDS calibration/<arm>_arm.json (zero-pose reading + direction per joint; the zero is written into each servo as an
offset, register 31, so the joint ranges stay clear of the 4095 -> 0 seam). Right arm calibrated 2026-12-24.
--arm both: the two arms do the SAME physical pose at the same time (mirror images), each on its own board; each move
lasts as long as the slower arm needs, so they start and stop together.
Angles are in PHYSICAL words, the same for the left and the right arm:
  up    shoulder pitch, + = arm forward / up (0 = hanging, 90 = straight forward), - = arm back      -25 .. 145
  out   shoulder roll,  + = arm out to the side, - = in toward the body                              -5 .. 100
  bend  elbow,          + = forearm forward / up (0 = straight)                                       0 .. 110
  froll forearm roll, wpitch wrist pitch, wpan wrist pan: direct servos, + = reading up; wrist pan -55 .. 90
  grip  gripper opening in crank degrees, 0 = closed .. 47
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import argparse, csv, json, math, os, sys, time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BAUD = 1_000_000
A_TORQUE, A_ACC, A_GOAL, A_SPEED, A_POS, A_LOAD, A_VOLT, A_TEMP = 40, 41, 42, 46, 56, 60, 62, 63
TPD = 4096 / 360.0                     # servo ticks per servo degree

# name: (servo id, zero-pose position (normal fit), servo degrees per joint degree, joint range (physical degrees))
JOINTS = {
    'up':     (1, 683,         2.0, (-25.0, 145.0)),
    'out':    (2, 1138,        2.0, (-5.0, 100.0)),
    'bend':   (3, 796,         2.0, (0.0, 110.0)),
    'froll':  (4, 2048,        1.0, (-120.0, 120.0)),
    'wpitch': (5, 2048,        1.0, (-100.0, 100.0)),
    'wpan':   (6, 2048,        1.0, (-55.0, 90.0)),   # as the model; right arm (wrist refitted 2026-12-24): - stops at -57.6
    'grip':   (7, 2048 - 273,  1.0, (0.0, 47.0)),
}
ORDER = list(JOINTS)

SERVO_DPS = 120.0                       # move speed limit, servo degrees per second (smooth start / stop)
RETURN_DPS = 60.0                       # the last move back to the rest (zero) pose: half speed
HOLD = 2.0
RATE = 50.0
MIN_UP = 0.0        # shoulder never swings BACK past hanging (a table stands behind the robot; user 2026-12-29)
# each arm's board (by its USB serial number, so ttyACM0 / 1 order does not matter); --port / --port_left / --port_right override
PORTS = {'left': '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91044077-if00',
         'right': '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90149220-if00'}


def ticks(name, deg, c):
    """c = (zero-pose reading, sign) from calibration/<arm>_arm.json"""
    return round(c[0] + c[1] * deg * JOINTS[name][2] * TPD)


def degrees(name, t, c):
    return (t - c[0]) * c[1] / (JOINTS[name][2] * TPD)


def args(doc, extra=None, both=True):
    ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--arm', choices=['left', 'right', 'both'] if both else ['left', 'right'], default='right')
    ap.add_argument('--port', help='board of the one arm (default: that arm\'s board by its serial number, see PORTS)')
    if both:
        ap.add_argument('--port_left', default=PORTS['left'], help='left arm board (with --arm both)')
        ap.add_argument('--port_right', default=PORTS['right'], help='right arm board (with --arm both)')
    ap.add_argument('--only', type=int, nargs='+', help='step numbers to run (see --list); the arm returns to hang after')
    ap.add_argument('--hold', type=float, default=HOLD, help='seconds at each pose (default 2)')
    ap.add_argument('--delay', type=float, default=3.0, help='seconds to wait before the first move (default 3)')
    ap.add_argument('--list', action='store_true', help='print the steps, no arm needed')
    ap.add_argument('--dry', action='store_true', help='read the arm and print the targets, no motion')
    ap.add_argument('--force', action='store_true', help='start even if a joint reads outside its range')
    if extra: extra(ap)                                    # script-specific options
    a = ap.parse_args()
    if a.arm != 'both' and not a.port and os.path.exists(PORTS[a.arm]):
        a.port = PORTS[a.arm]
    return a


def arm_ports(a):
    """[(arm, port), ...] for this run"""
    if a.arm == 'both':
        return [('left', a.port_left), ('right', a.port_right)]
    if not a.port:
        sys.exit(f'--port is needed (the {a.arm} arm\'s board {PORTS[a.arm]} is not plugged in), or --list')
    return [(a.arm, a.port)]


class Arm:
    """one arm on its own board: bus, calibration, smooth goals"""

    def __init__(self, name, port):
        from servo_setup import open_bus
        self.name, self.port = name, port
        if not os.path.exists(port) and port.startswith('/dev/serial/by-id/'):
            sys.exit(f'{name} arm: board {port} not plugged in (ls /dev/serial/by-id/)')
        self.scs, self.ph, self.pk = open_bus(port)
        self.sw = self.scs.GroupSyncWrite(self.ph, self.pk, A_GOAL, 2)

    def r2(self, sid, addr):
        for _ in range(5):
            try:
                v, res, _e = self.pk.read2ByteTxRx(self.ph, sid, addr)
            except IndexError:                            # cut-short reply (the SDK crashes on it): try again
                time.sleep(0.02); continue
            if res == self.scs.COMM_SUCCESS: return v
        raise RuntimeError(f'{self.name} arm, servo {sid}: no answer')

    def r1(self, sid, addr):
        for _ in range(5):
            try:
                v, res, _e = self.pk.read1ByteTxRx(self.ph, sid, addr)
            except IndexError:
                time.sleep(0.02); continue
            if res == self.scs.COMM_SUCCESS: return v
        raise RuntimeError(f'{self.name} arm, servo {sid}: no answer')

    def w1(self, sid, addr, v):
        for _ in range(3):
            if self.pk.write1ByteTxRx(self.ph, sid, addr, v)[0] == self.scs.COMM_SUCCESS: return
        raise RuntimeError(f'{self.name} arm, servo {sid}: write failed')

    def send(self, goal):                                 # {name: ticks} in one bus packet
        self.sw.clearParam()
        for j, t in goal.items():
            t = max(0, min(4095, int(t)))
            self.sw.addParam(JOINTS[j][0], [t & 0xFF, t >> 8])
        self.sw.txPacket()

    def check(self, run, force):
        """servos answer, calibration loaded, readings inside the ranges, every target clear of the seam"""
        scs, ph, pk = self.scs, self.ph, self.pk
        missing = [f'{j} (id {JOINTS[j][0]})' for j in ORDER if pk.ping(ph, JOINTS[j][0])[1] != scs.COMM_SUCCESS]
        if missing:
            sys.exit(f'{self.name} arm: no answer from: ' + ', '.join(missing) + '. Power on? Right board? '
                     f'python tools/servo_setup.py --port {self.port} scan')
        v = self.r1(JOINTS['up'][0], A_VOLT) / 10
        print(f'{self.name} arm ({self.port}): all 7 servos answer, supply {v:.1f} V')
        cp = os.path.join(HERE, 'calibration', f'{self.name}_arm.json')
        if not os.path.exists(cp):
            sys.exit(f'no calibration for the {self.name} arm ({cp}): calibrate first (zero pose + offsets)')
        C = json.load(open(cp))['joints']
        self.cal = {j: (C[j]['zero_ticks'], C[j]['sign']) for j in ORDER}       # (zero, sign) per joint
        self.start = {j: self.r2(JOINTS[j][0], A_POS) for j in ORDER}
        bad = []
        for j in ORDER:
            d = degrees(j, self.start[j], self.cal[j]); lo, hi = JOINTS[j][3]
            print(f'  {j:6s} id {JOINTS[j][0]}: reading {self.start[j]:4d} -> {d:6.1f} deg')
            if not lo - 20 <= d <= hi + 20: bad.append(f'{j} reads {d:.0f} deg')
        if bad and not force:
            sys.exit(f'{self.name} arm: readings outside the joint ranges: ' + ', '.join(bad) + '. Offsets lost or the '
                     'calibration file is for another arm (boards swapped?)? Check with --dry; --force to go on anyway.')
        for i, nm, p in run:                              # every target inside 0..4095 (never across the seam)
            for j in ORDER:
                t = ticks(j, p.get(j, 0), self.cal[j])
                assert 0 < t < 4095, f'{self.name} arm, pose {nm}: {j} -> {t} ticks, across the seam: recalibrate'
        self.cur = {j: float(self.start[j]) for j in ORDER}

    def goal(self, p):
        return {j: ticks(j, p.get(j, 0), self.cal[j]) for j in ORDER}

    def torque_on(self):
        for j in ORDER:                                   # smoothing is ours: servo speed / acceleration unlimited
            self.w1(JOINTS[j][0], A_ACC, 0)
            self.pk.write2ByteTxRx(self.ph, JOINTS[j][0], A_SPEED, 0)
        self.send(self.start)                             # hold where it is before the torque comes on
        for j in ORDER: self.w1(JOINTS[j][0], A_TORQUE, 1)

    def hold_here(self):
        self.send({j: self.r2(JOINTS[j][0], A_POS) for j in ORDER})


def run_steps(steps, a, tag):
    """steps = [(name, {joint: degrees}), ...] or (name, pose, hold seconds); joints not named are 0. Ends hanging.
    --arm both: both arms do each pose together."""
    hold = {}                                             # step index -> its own hold time (else a.hold)
    for i, st in enumerate(steps):
        if len(st) > 2: hold[i] = st[2]
    steps = [st[:2] for st in steps]
    for nm, p in steps:                                   # never command outside a joint's range
        for j, v in p.items():
            lo, hi = JOINTS[j][3]
            assert lo <= v <= hi, f'step {nm}: {j} {v} outside {lo}..{hi}'
        assert p.get('up', 0.0) >= MIN_UP, f'step {nm}: shoulder back to {p["up"]} (never behind: table)'
    if a.list:
        for i, (nm, p) in enumerate(steps):
            print(f'{i:2d}  {nm:44s} ' + '  '.join(f'{j} {p.get(j, 0):g}' for j in ORDER))
        return
    if a.only:
        run = [(i, *steps[i]) for i in a.only] + [(-1, 'hang (zero pose)', {})]
    else:
        run = [(i, *p) for i, p in enumerate(steps)]
        if run[-1][2]: run.append((-1, 'hang (zero pose)', {}))
    ports = arm_ports(a)
    if len(ports) == 2 and os.path.realpath(ports[0][1]) == os.path.realpath(ports[1][1]):
        sys.exit('--port_left and --port_right are the same board')
    arms = [Arm(n, p) for n, p in ports]
    for arm in arms:                                      # 1. servos answer, 2. calibration, readings, seam
        arm.check(run, a.force)

    if a.dry:
        for arm in arms:
            print(f'\n{arm.name} arm targets (ticks):')
            for i, nm, p in run:
                g = arm.goal(p)
                print(f'{i:2d} {nm:44s} ' + ' '.join(f'{j}={g[j]:4d}' for j in ORDER))
        return

    os.makedirs(os.path.join(HERE, 'reports'), exist_ok=True)
    out = os.path.join(HERE, 'reports', f'{tag}_{a.arm}_{time.strftime("%Y%m%d_%H%M%S")}.csv')
    rows = []
    for arm in arms:
        arm.torque_on()
    who = 'both arms together' if len(arms) == 2 else f'{arms[0].name} arm'
    print(f'\n{len(run)} poses, {who}, {a.hold:g} s each' + (' (gripper steps shorter)' if hold else '') +
          '. Ctrl+C = stop and hold.')
    for k in range(int(a.delay), 0, -1):
        print(f'  starting in {k} ...', flush=True); time.sleep(1)
    time.sleep(a.delay - int(a.delay))
    print()
    try:
        for n, (i, nm, p) in enumerate(run):
            goals = {arm.name: arm.goal(p) for arm in arms}
            span = max(abs(goals[arm.name][j] - arm.cur[j]) for arm in arms for j in ORDER) / TPD  # biggest servo move, deg
            last = n == len(run) - 1 and not any(p.values())                # final return to rest: slower
            T = max(1.0 if last else 0.6, span / (RETURN_DPS if last else SERVO_DPS) * 1.5)   # cosine: peak 1.57 x average
            nst = max(1, int(T * RATE))
            t0 = time.time()
            for s_ in range(1, nst + 1):
                f = 0.5 - 0.5 * math.cos(math.pi * s_ / nst)
                for arm in arms:
                    g = goals[arm.name]
                    arm.send({j: arm.cur[j] + (g[j] - arm.cur[j]) * f for j in ORDER})
                time.sleep(max(0.0, t0 + s_ / RATE - time.time()))
            for arm in arms:
                arm.cur = {j: float(goals[arm.name][j]) for j in ORDER}
            print(f'[{n + 1}/{len(run)}] pose {i}: {nm}  (move {T:.1f} s)')
            time.sleep(hold.get(i, a.hold))
            for arm in arms:
                if len(arms) > 1: print(f'   {arm.name}:')
                for j in ORDER:
                    sid = JOINTS[j][0]
                    t = arm.r2(sid, A_POS); ld = arm.r2(sid, A_LOAD); tmp = arm.r1(sid, A_TEMP)
                    load = (ld & 0x3FF) / 10.0 * (-1 if ld & 0x400 else 1)  # % of max torque, sign = direction
                    want = p.get(j, 0.0); got = degrees(j, t, arm.cal[j]); err = got - want
                    flag = '  <-- off by > 3 deg' if abs(err) > 3 else ''
                    flag += '  <-- load > 70 %' if abs(load) > 70 else ''
                    flag += '  <-- hot' if tmp >= 60 else ''
                    print(f'     {j:6s} want {want:6.1f}  got {got:6.1f}  err {err:5.1f} deg   load {load:6.1f} %  {tmp:2d} C{flag}')
                    rows.append(dict(arm=arm.name, pose=i, name=nm, joint=j, servo_id=sid, want_deg=want,
                                     got_deg=round(got, 2), err_deg=round(err, 2), goal_ticks=goals[arm.name][j],
                                     read_ticks=t, load_pct=load, temp_c=tmp))
    except KeyboardInterrupt:
        for arm in arms:
            arm.hold_here()
        print('\nstopped: holding here (torque on). Turn off with: ' +
              ' ; '.join(f'python tools/servo_setup.py --port {arm.port} off' for arm in arms) +
              ' (support the arms first if they are not hanging)')
    finally:
        if rows:
            with open(out, 'w', newline='') as f:
                wr = csv.DictWriter(f, fieldnames=list(rows[0])); wr.writeheader(); wr.writerows(rows)
            for arm in arms:
                rr = [r for r in rows if r['arm'] == arm.name]
                worst = max(rr, key=lambda r: abs(r['err_deg']))
                heavy = max(rr, key=lambda r: abs(r['load_pct']))
                print(f'\n{arm.name} arm: worst error {worst["joint"]} {worst["err_deg"]:+.1f} deg at pose {worst["pose"]} '
                      f'({worst["name"]}); highest load {heavy["joint"]} {heavy["load_pct"]:.0f} % at pose {heavy["pose"]} '
                      f'({heavy["name"]})')
            print('report:', out)
    print('arms left hanging with torque ON; turn off with: ' +
          ' ; '.join(f'python tools/servo_setup.py --port {arm.port} off' for arm in arms))


if __name__ == '__main__':
    sys.exit('shared code: run arm_poses.py or arm_joint_test.py')
