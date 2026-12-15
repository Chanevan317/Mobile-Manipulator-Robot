"""Teleoperate the REAL follower arm with the leader (no sim, no recording yet). Run in lerobot_env or env_isaaclab.

    python train_pipeline/follower/teleop_real.py --leader_port /dev/serial/by-id/...A... --follower_port /dev/serial/by-id/...B... --dry_run
    python train_pipeline/follower/teleop_real.py --leader_port ... --follower_port ...            # real motion
    ... --max_speed 60      deg/s per joint (default 60; the servos can do ~270)
    ... --torque 50         torque limit, % of the servo's max (arm joints; default 50); --gripper_torque 40
    ... --keep_torque       leave the arm holding its pose at the end (default: torque off after a 3 s warning)

Needs both calibrations: train_pipeline/leader/calibration/leader_mono.json and follower/calibration/follower_mono.json.
LEADER_PORT / FOLLOWER_PORT in the environment work too. Use /dev/serial/by-id/ names: the two boards' ttyACM numbers
can swap between plug-ins.

Safety layers, in order:
  1. --dry_run first: torque stays off, the table shows what the follower WOULD do; move the leader and check every
     joint turns the right way.
  2. Start: goal = where the follower is now, torque on, then it moves to the leader's pose SLOWLY (15 deg/s).
  3. Every command clamped to the URDF limits (follower_arm), and the servos refuse anything 3 deg past them
     (their own position limits, written by calibrate.py).
  4. Speed limit per joint (--max_speed) and a torque limit (--torque); the gripper with LeRobot's protections
     (torque limit, protection current, overload torque: it can squeeze an object without burning).
  5. Stops (holds still, then torque off) if: an arm joint lags its goal by more than 25 deg for 1 s (blocked / hit
     something), a servo is hotter than 65 C, the supply drops under 6.0 V, or the leader can't be read 10 times in a row.
  6. Ctrl+C: stops the same way. SUPPORT THE WRIST before the torque goes off: the pitch / roll / gripper drop.
"""
import argparse, math, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..', 'leader'))
import follower_arm as FA                                                 # noqa: E402
import leader_arm as LA                                                   # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--leader_port', default=os.environ.get('LEADER_PORT'))
ap.add_argument('--follower_port', default=os.environ.get('FOLLOWER_PORT'))
ap.add_argument('--leader_name', default=LA.DEFAULT_NAME)
ap.add_argument('--follower_name', default=FA.DEFAULT_NAME)
ap.add_argument('--dry_run', action='store_true')
ap.add_argument('--max_speed', type=float, default=60.0)
ap.add_argument('--start_speed', type=float, default=15.0)
ap.add_argument('--torque', type=float, default=50.0)
ap.add_argument('--gripper_torque', type=float, default=40.0)
ap.add_argument('--hz', type=float, default=60.0)
ap.add_argument('--keep_torque', action='store_true')
ap.add_argument('--min_volt', type=float, default=6.0, help='stop below this supply voltage (7.4 V servos; 5 for a 5 V test supply)')
args = ap.parse_args()
if not args.leader_port or not args.follower_port:
    ap.error('give --leader_port and --follower_port (ls -l /dev/serial/by-id/)')
if os.path.realpath(args.leader_port) == os.path.realpath(args.follower_port):
    ap.error('the leader and follower ports are the same device')

LAG_DEG, LAG_S, HOT_C, LOW_V = 25.0, 1.0, 65, 6.0
GRIP_SPEED = 0.10                                   # m/s (both jaws)
NAMES = [n for _, _, n, _ in FA.JOINTS]

leader = LA.Leader(port=args.leader_port, name=args.leader_name)
fol = FA.Follower(port=args.follower_port, name=args.follower_name)
bus = fol.bus


def configure():
    """Servo gains + limits for teleop (SRAM, plus the gripper's EEPROM protections when they differ)."""
    for j, sid, _, lim in FA.JOINTS:
        bus.write(sid, 'p', 16); bus.write(sid, 'd', 32); bus.write(sid, 'i', 0)       # LeRobot's SO-100 follower gains
        bus.write(sid, 'accel', 100)
        pct = args.gripper_torque if lim is None else (max(args.torque, 90.0) if j == 'wrist_pitch' else args.torque)   # pitch 90 %: lifts gripper + camera (real_common.PITCH_TORQUE)
        bus.write(sid, 'torque_lim', int(10 * min(max(pct, 5), 100)))
        if lim is None:
            for reg, v in (('prot_current', 250), ('overload', 25)):
                if bus.read(sid, reg) != v:
                    bus.write_eeprom(sid, reg, v)


def table(lead, goal, now, extra):
    rows = [f'  {"JOINT":12s} {"LEADER":>9s} {"GOAL":>9s} {"FOLLOWER":>9s} {"LAG":>7s}']
    for j, sid, n, lim in FA.JOINTS:
        if lim is None:
            f = lambda v: f'{v * 1000:7.1f}mm'
        else:
            f = lambda v: f'{math.degrees(v):+8.1f}d'
        lag = '' if now is None else (f'{(goal[n] - now[n]) * 1000:+6.1f}' if lim is None else f'{math.degrees(goal[n] - now[n]):+6.1f}')
        rows.append(f'  {j:12s} {f(lead[n]):>9s} {f(goal[n]):>9s} {"" if now is None else f(now[n]):>9s} {lag:>7s}')
    return rows + ['', '  ' + extra]


def show(lines, state={'n': 0}):
    if state['n']:
        sys.stdout.write(f'\033[{state["n"]}F')
    sys.stdout.write(''.join('\033[2K' + ln + '\n' for ln in lines)); sys.stdout.flush()
    state['n'] = len(lines)


def step_toward(cur, target, dt, speed_deg):
    out = {}
    for j, sid, n, lim in FA.JOINTS:
        mx = (GRIP_SPEED if lim is None else math.radians(speed_deg)) * dt
        out[n] = cur[n] + max(-mx, min(mx, target[n] - cur[n]))
    return out


def clamp(cmd):
    """The same clamp the goal ticks get (so the displayed goal is the real one)."""
    return fol.to_si({**{sid: 0 for _, sid, _, _ in FA.JOINTS}, **fol.ticks(cmd)})


stop_why = None
dt = 1.0 / args.hz
try:
    if args.dry_run:
        bus.torque(False)
        print('DRY RUN: torque OFF. Move the leader; the follower table shows what it WOULD do. Ctrl+C to stop.\n')
        while True:
            lead = leader.read(); goal = clamp(lead); now = fol.state()
            show(table(lead, goal, now, 'GOAL = where the follower would go; FOLLOWER = where it is (move it by hand to compare).'))
            time.sleep(0.05)
    configure()
    now = fol.state()
    bus.write_goals(fol.ticks(now))                     # goal = here, BEFORE the torque comes on: no jump
    bus.torque(True)
    print(f'torque ON ({args.torque:.0f} %, gripper {args.gripper_torque:.0f} %). Moving to the leader\'s pose at '
          f'{args.start_speed:.0f} deg/s ... Ctrl+C stops.\n')
    cur, mode, lag_since, misses, k, t_stat, health = clamp(now), 'start', None, 0, 0, 0.0, ''
    t0 = time.time()
    while True:
        tick = time.time()
        try:
            lead = leader.read(); misses = 0
        except IOError:
            misses += 1
            if misses >= 10:
                stop_why = 'the leader could not be read 10 times in a row'; break
            time.sleep(dt); continue
        target = clamp(lead)
        cur = step_toward(cur, target, dt, args.start_speed if mode == 'start' else args.max_speed)
        bus.write_goals(fol.ticks(cur))
        if mode == 'start' and all(abs(cur[n] - target[n]) < (0.002 if n == 'gripper.pos' else math.radians(1)) for n in NAMES):
            mode = 'follow'
        if k % 3 == 0:                                   # read back at 20 Hz: lag check + table
            now = fol.state()
            lagging = [n for _, _, n, lim in FA.JOINTS if lim is not None and abs(math.degrees(cur[n] - now[n])) > LAG_DEG]
            if lagging:
                lag_since = lag_since or tick
                if tick - lag_since > LAG_S:
                    stop_why = f'{lagging} more than {LAG_DEG:.0f} deg behind its goal for {LAG_S:.0f} s (blocked?)'; break
            else:
                lag_since = None
            if tick - t_stat > 0.5:                      # one servo's health per 0.5 s (3 s round)
                sid = FA.JOINTS[(k // 3) % 6][1]; st = bus.status(sid); t_stat = tick
                if st['temp'] >= HOT_C:
                    stop_why = f'servo {sid} at {st["temp"]} C'; break
                if st['volt'] < args.min_volt:
                    stop_why = f'supply {st["volt"]:.1f} V at servo {sid}'; break
                health = f'servo {sid}: {st["temp"]} C, {st["volt"]:.1f} V, load {st["load"]:+.0f} %'
            show(table(lead, cur, now, f'{mode.upper()}  {k / max(tick - t0, 1e-3):3.0f} Hz   ' + health))
        k += 1
        time.sleep(max(0.0, dt - (time.time() - tick)))
except KeyboardInterrupt:
    stop_why = stop_why or 'Ctrl+C'
finally:
    if not args.dry_run:
        try:
            bus.write_goals(fol.ticks(fol.state()))      # hold where it is
            print(f'\nSTOPPED: {stop_why}. Holding the pose.')
            if args.keep_torque:
                print('torque left ON (--keep_torque)')
            else:
                for s in (3, 2, 1):
                    print(f'  torque OFF in {s} s: SUPPORT THE WRIST AND GRIPPER'); time.sleep(1)
                bus.torque(False); print('  torque off')
        except Exception as e:
            print(f'!! could not stop cleanly ({e}): switch the servo power off')
    leader.close(); fol.close()
