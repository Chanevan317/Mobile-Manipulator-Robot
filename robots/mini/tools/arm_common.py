"""Shared code for the mini arm tests (arm_poses.py, arm_joint_test.py): calibration, smooth moves, readings, report.

NEEDS calibration/<arm>_arm.json (zero-pose reading + direction per joint; the zero is written into each servo as an
offset, register 31, so the joint ranges stay clear of the 4095 -> 0 seam). Right arm calibrated 2026-12-24.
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
HOLD = 2.0
RATE = 50.0


def ticks(name, deg, c):
    """c = (zero-pose reading, sign) from calibration/<arm>_arm.json"""
    return round(c[0] + c[1] * deg * JOINTS[name][2] * TPD)


def degrees(name, t, c):
    return (t - c[0]) * c[1] / (JOINTS[name][2] * TPD)


def args(doc, extra=None):
    ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port')
    ap.add_argument('--arm', choices=['left', 'right'], default='right')
    ap.add_argument('--only', type=int, nargs='+', help='step numbers to run (see --list); the arm returns to hang after')
    ap.add_argument('--hold', type=float, default=HOLD, help='seconds at each pose (default 2)')
    ap.add_argument('--delay', type=float, default=3.0, help='seconds to wait before the first move (default 3)')
    ap.add_argument('--list', action='store_true', help='print the steps, no arm needed')
    ap.add_argument('--dry', action='store_true', help='read the arm and print the targets, no motion')
    ap.add_argument('--force', action='store_true', help='start even if a joint reads outside its range')
    if extra: extra(ap)                                    # script-specific options
    return ap.parse_args()


def run_steps(steps, a, tag):
    """steps = [(name, {joint: degrees}), ...] or (name, pose, hold seconds); joints not named are 0. Ends hanging."""
    hold = {}                                             # step index -> its own hold time (else a.hold)
    for i, st in enumerate(steps):
        if len(st) > 2: hold[i] = st[2]
    steps = [st[:2] for st in steps]
    for nm, p in steps:                                   # never command outside a joint's range
        for j, v in p.items():
            lo, hi = JOINTS[j][3]
            assert lo <= v <= hi, f'step {nm}: {j} {v} outside {lo}..{hi}'
    if a.list:
        for i, (nm, p) in enumerate(steps):
            print(f'{i:2d}  {nm:44s} ' + '  '.join(f'{j} {p.get(j, 0):g}' for j in ORDER))
        return
    if not a.port:
        sys.exit('--port is needed (e.g. /dev/ttyACM0), or --list')
    if a.only:
        run = [(i, *steps[i]) for i in a.only] + [(-1, 'hang (zero pose)', {})]
    else:
        run = [(i, *p) for i, p in enumerate(steps)]
        if run[-1][2]: run.append((-1, 'hang (zero pose)', {}))
    from servo_setup import open_bus
    scs, ph, pk = open_bus(a.port)
    sw = scs.GroupSyncWrite(ph, pk, A_GOAL, 2)

    def r2(sid, addr):
        for _ in range(3):
            v, res, _e = pk.read2ByteTxRx(ph, sid, addr)
            if res == scs.COMM_SUCCESS: return v
        raise RuntimeError(f'servo {sid}: no answer')

    def r1(sid, addr):
        for _ in range(3):
            v, res, _e = pk.read1ByteTxRx(ph, sid, addr)
            if res == scs.COMM_SUCCESS: return v
        raise RuntimeError(f'servo {sid}: no answer')

    def w1(sid, addr, v):
        for _ in range(3):
            if pk.write1ByteTxRx(ph, sid, addr, v)[0] == scs.COMM_SUCCESS: return
        raise RuntimeError(f'servo {sid}: write failed')

    def send(goal):                                       # {name: ticks} in one bus packet
        sw.clearParam()
        for j, t in goal.items():
            t = max(0, min(4095, int(t)))
            sw.addParam(JOINTS[j][0], [t & 0xFF, t >> 8])
        sw.txPacket()

    # 1. every servo answers
    missing = [f'{j} (id {JOINTS[j][0]})' for j in ORDER if pk.ping(ph, JOINTS[j][0])[1] != scs.COMM_SUCCESS]
    if missing:
        sys.exit('no answer from: ' + ', '.join(missing) + '. Power on? Right board? python tools/servo_setup.py --port ... scan')
    v = r1(JOINTS['up'][0], A_VOLT) / 10
    print(f'{a.arm} arm: all 7 servos answer, supply {v:.1f} V')

    # 2. calibration: zero-pose reading + direction per joint (offsets written into the servos, see calibration/)
    cp = os.path.join(HERE, 'calibration', f'{a.arm}_arm.json')
    if not os.path.exists(cp):
        sys.exit(f'no calibration for the {a.arm} arm ({cp}): calibrate first (zero pose + offsets)')
    C = json.load(open(cp))['joints']
    other = {j: (C[j]['zero_ticks'], C[j]['sign']) for j in ORDER}       # (zero, sign) per joint
    start = {j: r2(JOINTS[j][0], A_POS) for j in ORDER}
    bad = []
    for j in ORDER:
        d = degrees(j, start[j], other[j]); lo, hi = JOINTS[j][3]
        print(f'  {j:6s} id {JOINTS[j][0]}: reading {start[j]:4d} -> {d:6.1f} deg')
        if not lo - 20 <= d <= hi + 20: bad.append(f'{j} reads {d:.0f} deg')
    if bad and not a.force:
        sys.exit('readings outside the joint ranges: ' + ', '.join(bad) + '. Offsets lost or the calibration file is for '
                 'another arm? Check with --dry; --force to go on anyway.')
    for i, nm, p in run:                                  # every target inside 0..4095 (never across the seam)
        for j in ORDER:
            t = ticks(j, p.get(j, 0), other[j])
            assert 0 < t < 4095, f'pose {nm}: {j} -> {t} ticks, across the seam: recalibrate'

    if a.dry:
        for i, nm, p in run:
            print(f'{i:2d} {nm:44s} ' + ' '.join(f'{j}={ticks(j, p.get(j, 0), other[j]):4d}' for j in ORDER))
        return

    os.makedirs(os.path.join(HERE, 'reports'), exist_ok=True)
    out = os.path.join(HERE, 'reports', f'{tag}_{a.arm}_{time.strftime("%Y%m%d_%H%M%S")}.csv')
    rows = []
    for j in ORDER:                                       # smoothing is ours: servo speed / acceleration unlimited
        w1(JOINTS[j][0], A_ACC, 0)
        pk.write2ByteTxRx(ph, JOINTS[j][0], A_SPEED, 0)
    send(start)                                           # hold where it is before the torque comes on
    for j in ORDER: w1(JOINTS[j][0], A_TORQUE, 1)
    cur = {j: float(start[j]) for j in ORDER}
    print(f'\n{len(run)} poses, {a.hold:g} s each' + (' (gripper steps shorter)' if hold else '') + '. Ctrl+C = stop and hold.')
    for k in range(int(a.delay), 0, -1):
        print(f'  starting in {k} ...', flush=True); time.sleep(1)
    time.sleep(a.delay - int(a.delay))
    print()
    try:
        for n, (i, nm, p) in enumerate(run):
            goal = {j: ticks(j, p.get(j, 0), other[j]) for j in ORDER}
            span = max(abs(goal[j] - cur[j]) for j in ORDER) / TPD          # biggest servo move, degrees
            T = max(0.6, span / SERVO_DPS * 1.5)                            # cosine: peak speed 1.57 x the average
            steps = max(1, int(T * RATE))
            t0 = time.time()
            for s in range(1, steps + 1):
                f = 0.5 - 0.5 * math.cos(math.pi * s / steps)
                send({j: cur[j] + (goal[j] - cur[j]) * f for j in ORDER})
                time.sleep(max(0.0, t0 + s / RATE - time.time()))
            cur = {j: float(goal[j]) for j in ORDER}
            print(f'[{n + 1}/{len(run)}] pose {i}: {nm}  (move {T:.1f} s)')
            time.sleep(hold.get(i, a.hold))
            for j in ORDER:
                sid = JOINTS[j][0]
                t = r2(sid, A_POS); ld = r2(sid, A_LOAD); tmp = r1(sid, A_TEMP)
                load = (ld & 0x3FF) / 10.0 * (-1 if ld & 0x400 else 1)        # % of max torque, sign = direction
                want = p.get(j, 0.0); got = degrees(j, t, other[j]); err = got - want
                flag = '  <-- off by > 3 deg' if abs(err) > 3 else ''
                flag += '  <-- load > 70 %' if abs(load) > 70 else ''
                flag += '  <-- hot' if tmp >= 60 else ''
                print(f'     {j:6s} want {want:6.1f}  got {got:6.1f}  err {err:5.1f} deg   load {load:6.1f} %  {tmp:2d} C{flag}')
                rows.append(dict(pose=i, name=nm, joint=j, servo_id=sid, want_deg=want, got_deg=round(got, 2),
                                 err_deg=round(err, 2), goal_ticks=goal[j], read_ticks=t, load_pct=load, temp_c=tmp))
    except KeyboardInterrupt:
        now = {j: r2(JOINTS[j][0], A_POS) for j in ORDER}
        send(now)
        print('\nstopped: holding here (torque on). Turn off with: python tools/servo_setup.py --port', a.port, 'off'
              ' (support the arm first if it is not hanging)')
    finally:
        if rows:
            with open(out, 'w', newline='') as f:
                wr = csv.DictWriter(f, fieldnames=list(rows[0])); wr.writeheader(); wr.writerows(rows)
            worst = max(rows, key=lambda r: abs(r['err_deg']))
            heavy = max(rows, key=lambda r: abs(r['load_pct']))
            print(f'\nworst error: {worst["joint"]} {worst["err_deg"]:+.1f} deg at pose {worst["pose"]} ({worst["name"]})')
            print(f'highest load: {heavy["joint"]} {heavy["load_pct"]:.0f} % at pose {heavy["pose"]} ({heavy["name"]})')
            print('report:', out)
    print('arm left hanging with torque ON; turn it off with: python tools/servo_setup.py --port', a.port, 'off')




if __name__ == '__main__':
    sys.exit('shared code: run arm_poses.py or arm_joint_test.py')
