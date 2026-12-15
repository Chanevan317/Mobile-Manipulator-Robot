"""Move the REAL follower through a set of poses in a loop (bench test: tracking, droop, heat, cables). No leader needed.
Run in lerobot_env.

    python train_pipeline/follower/pose_loop.py --follower_port /dev/serial/by-id/... --min_volt 5.0
    ... --loops 3            how many rounds (0 = until Q / Ctrl+C; default 1)
    ... --speed 30           deg/s for the joint that moves furthest (all joints start and stop together)
    ... --hold 1.5           seconds at each pose (it prints where each joint really is: the error column)
    ... --dry_run            torque off: only prints the poses

Poses (deg; gripper = opening in mm, both jaws): self-collision checked on the URDF, poses and the straight moves
between them (60 samples, clean). Nothing outside the arm is known: clear the space around it first, the hand reaches
about 0.5 m and dips up to 30 deg below level. Same safety rules as teleop_real.py: torque limit, stop when a joint is
stuck > 25 deg behind for 1 s, a servo > 65 C, or the supply < --min_volt; Q or Ctrl+C: hold, 3 s warning, torque off.
"""
import argparse, math, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import real_common as RC                                                  # noqa: E402
import follower_arm as FA                                                 # noqa: E402

# name, (shoulder, elbow, wrist pan, wrist pitch (+ = tip down), wrist roll) deg, gripper opening mm
POSES = [
    ('home',        (0, 0, 0, 0, 0), 30),
    ('reach left',  (45, -40, -10, 0, 0), 30),
    ('reach right', (-45, 40, 10, 0, 0), 30),
    ('curl left',   (30, 90, 60, 10, 0), 10),
    ('curl right',  (-30, -90, -60, 10, 0), 10),
    ('look down',   (0, 20, -20, 30, 0), 60),
    ('roll +',      (0, 20, -20, 30, 60), 60),
    ('roll -',      (0, 20, -20, 30, -60), 60),
    ('pitch up',    (0, 0, 0, -10, 0), 0),
    ('wrist pan',   (20, -30, 70, 20, 0), 40),
]

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--follower_port', default=os.environ.get('FOLLOWER_PORT'))
ap.add_argument('--loops', type=int, default=1)
ap.add_argument('--speed', type=float, default=30.0)
ap.add_argument('--hold', type=float, default=1.5)
ap.add_argument('--torque', type=float, default=50.0)
ap.add_argument('--gripper_torque', type=float, default=40.0)
ap.add_argument('--min_volt', type=float, default=6.0, help='5.0 with the 5.4 V test supply')
ap.add_argument('--dry_run', action='store_true')
ap.add_argument('--keep_torque', action='store_true')
args = ap.parse_args()


def pose_si(deg, grip_mm):
    q = {n: math.radians(v) for n, v in zip(RC.NAMES[:5], deg)}
    q['gripper.pos'] = grip_mm / 1000.0
    return q


if args.dry_run:
    for name, deg, g in POSES:
        print(f'  {name:12s} {" ".join(f"{v:+5.0f}" for v in deg)}   gripper {g} mm')
    sys.exit(0)
if not args.follower_port:
    ap.error('give --follower_port (ls -l /dev/serial/by-id/)')

fol = FA.Follower(port=args.follower_port)
guard = RC.Guard(fol.bus, args.min_volt)
dt, why = 1.0 / 60, None


def move(cur, target, speed):
    """Straight line in joint space, all joints together, the furthest at `speed` deg/s (gripper <= 0.05 m/s)."""
    span = max(max(abs(math.degrees(target[n] - cur[n])) for n in RC.NAMES[:5]) / speed,
               abs(target['gripper.pos'] - cur['gripper.pos']) / 0.05, 0.3)
    t0 = time.time()
    while True:
        tick = time.time(); s = min(1.0, (tick - t0) / span)
        s = 0.5 - 0.5 * math.cos(math.pi * s)                    # smooth start and stop
        goal = {n: cur[n] + (target[n] - cur[n]) * s for n in RC.NAMES}
        fol.bus.write_goals(fol.ticks(goal))
        stop = guard.check(goal, fol.state(), tick)
        if stop:
            raise RuntimeError(stop)
        if tick - t0 >= span:
            return goal
        time.sleep(max(0.0, dt - (time.time() - tick)))


try:
    RC.configure(fol.bus, args.torque, args.gripper_torque)
    cur = RC.torque_on_here(fol)
    print(f'torque ON. {len(POSES)} poses, {args.speed:.0f} deg/s, {"endless" if args.loops == 0 else args.loops} loop(s). '
          f'Q or Ctrl+C stops.\n  {"pose":12s} {"error at the pose (deg; gripper mm):":40s}')
    print(f'  {"":12s} ' + ' '.join(f'{n.split(".")[0][:7]:>7s}' for n in RC.NAMES))
    with RC.Keys() as keys:
        k = 0
        while args.loops == 0 or k < args.loops:
            for name, deg, g in POSES + ([] if args.loops == 0 or k < args.loops - 1 else [POSES[0]]):
                cur = move(cur, RC.clamp(fol, pose_si(deg, g)), args.speed)
                t_end = time.time() + args.hold
                while time.time() < t_end:
                    if keys.get() == 'q':
                        raise KeyboardInterrupt
                    stop = guard.check(cur, fol.state(), time.time())
                    if stop:
                        raise RuntimeError(stop)
                    time.sleep(0.05)
                now = fol.state()
                err = ' '.join(f'{(now[n] - cur[n]) * 1000:+7.1f}' if n == 'gripper.pos' else f'{math.degrees(now[n] - cur[n]):+7.1f}'
                               for n in RC.NAMES)
                print(f'  {name:12s} {err}   {guard.health}', flush=True)
                if keys.get() == 'q':
                    raise KeyboardInterrupt
            k += 1
            print(f'  -- loop {k} done', flush=True)
    why = 'all loops done'
except KeyboardInterrupt:
    why = 'Q / Ctrl+C'
except RuntimeError as e:
    why = str(e)
finally:
    RC.safe_stop(fol, why, args.keep_torque)
    fol.close()
