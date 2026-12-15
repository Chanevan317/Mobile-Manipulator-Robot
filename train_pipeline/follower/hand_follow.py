"""The REAL follower follows your hand with its wrist camera (experiment, 2026-12-14). Run in lerobot_env.

    python train_pipeline/follower/hand_follow.py --follower_port /dev/serial/by-id/... --min_volt 5.0
    ... --grasp            also mode 2 (an object in your hand: open, come in, close on it). Without it: mode 1 only.
    ... --dry_run          camera + window only, the arm does NOT move (the joints it would command are shown)

Mode 1 (no object): keep --safe (0.35 m) from your hand. Hand closer -> back away (--back_speed 0.06 m/s); hand
further -> follow (--fwd_speed 0.05 m/s; user: 0.02 was far too slow). Palm left / right -> the gripper turns toward it (--turn_speed 20 deg/s,
at most --heading_max 70 deg from straight ahead; the whole arm swings slowly after it); palm up / down -> wrist pitch
tilts the view (15 deg/s). Every joint is capped at --max_speed 45 deg/s (user: slow to moderate speeds only).
No lift: the arm cannot go up or down, only tilt (pitch -15 .. --pitch_max deg).
Mode 2 (--grasp, an object seen in your hand for 2 of 3 looks): gripper opens fully, the target distance drops to
--grasp_dist and the palm is aimed low in the picture (the object comes between the jaws). When the object's box sits
low and centred and big for 0.5 s -> the jaws close at --gripper_torque (20 %). Still open after closing = it holds
something -> HOLDING: following stops, the arm holds still. O = open the jaws again and go back to following.

Start: torque on, the arm moves slowly (15 deg/s) to NEUTRAL (straight, gripper level) and waits PAUSED. Keys (in the
window or the terminal): SPACE = first: slowly to the follow start pose, then pause / resume; O open the jaws (release);
Q (or Ctrl+C) = slowly back to NEUTRAL and HOLD it, torque stays on. After a fault stop (blocked joint, hot servo, low
supply) it does NOT move: holds, 3 s warning, torque off.
Stops itself when: the hand is lost for > 0.3 s (holds still until it is back), a joint lags > 25 deg for 1 s, a servo
> 65 C, the supply < --min_volt. When the arm is pulled in as far as it goes and your hand still comes closer, it holds
still (TOO CLOSE): the servos are weak, but move your hand away.
"""
import argparse, math, os, sys, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import real_common as RC                                                  # noqa: E402
import follower_arm as FA                                                 # noqa: E402
import hand_track as HT                                                   # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--follower_port', default=os.environ.get('FOLLOWER_PORT'))
ap.add_argument('--camera', default=os.environ.get('WRIST_CAM', '/dev/v4l/by-id/usb-HD_Camera_Manufacturer_USB_2.0_Camera-video-index0'))
ap.add_argument('--safe', type=float, default=0.35, help='m, kept from the hand in mode 1')
ap.add_argument('--band', type=float, default=0.03, help='m, no distance motion within +- this')
ap.add_argument('--back_speed', type=float, default=0.06, help='m/s, backing away')
ap.add_argument('--fwd_speed', type=float, default=0.05, help='m/s, following')
ap.add_argument('--turn_speed', type=float, default=20.0, help='deg/s, heading')
ap.add_argument('--pitch_speed', type=float, default=15.0, help='deg/s')
ap.add_argument('--pitch_max', type=float, default=30.0, help='deg, tip down (keep the jaws off the table)')
ap.add_argument('--max_speed', type=float, default=45.0, help='deg/s, cap on every joint')
ap.add_argument('--heading_max', type=float, default=70.0, help='deg from straight ahead')
ap.add_argument('--grasp', action='store_true')
ap.add_argument('--grasp_dist', type=float, default=0.18, help='m, camera -> hand in mode 2')
ap.add_argument('--torque', type=float, default=50.0)
ap.add_argument('--gripper_torque', type=float, default=20.0)
ap.add_argument('--min_volt', type=float, default=6.0, help='5.0 with the 5.4 V test supply')
ap.add_argument('--flip_x', action='store_true', help='camera mounted turned: palm right turns the arm the wrong way')
ap.add_argument('--flip_y', action='store_true', help='palm up tilts the wrong way')
ap.add_argument('--dry_run', action='store_true')
ap.add_argument('--keep_torque', action='store_true')
args = ap.parse_args()

# ----------------------------------------------------------------------------------------- planar arm (no lift)
L1 = L2 = 0.13                                             # shoulder -> elbow -> wrist pan (URDF joint origins)
ELB_MIN, ELB_MAX = math.radians(15), math.radians(120)     # elbow bend kept in here: straight = singular, 125 = limit
SH_LIM, WP_LIM = math.radians(110), math.radians(115)      # 5 / 7 deg inside the URDF limits
PITCH_MIN = math.radians(-15)
SWING = math.radians(12)                                   # rad/s, the arm swings after the heading (see below)
GRIP_OPEN, GRIP_SHUT = 0.085, 0.0
START = dict(zip(RC.NAMES, (math.radians(-30), math.radians(60), math.radians(-30), 0.0, 0.0, 0.01)))
# NEUTRAL (user 2026-12-14: "every time at start and end, keep the arm at neutral pose with pitch up"): the straight zero
# pose, gripper level ("pitch up"): goal 6.6 deg above level = the droop at P 16 / 5.4 V, so it SITS level (measured)
NEUTRAL = dict(zip(RC.NAMES, (0.0, 0.0, 0.0, math.radians(-6.6), 0.0, 0.01)))


def fk(q):
    a1, a12 = q['shoulder.pos'], q['shoulder.pos'] + q['elbow.pos']
    return (L1 * math.cos(a1) + L2 * math.cos(a12), L1 * math.sin(a1) + L2 * math.sin(a12),
            a12 + q['wrist_pan.pos'])


def ik(x, y, psi, sign):
    """Wrist-pan axis (x, y) + heading psi -> (shoulder, elbow, wrist pan) or None if outside the kept range."""
    c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if not -1 <= c2 <= 1:
        return None
    q2 = sign * math.acos(c2)
    if not ELB_MIN <= abs(q2) <= ELB_MAX:
        return None
    q1 = math.atan2(y, x) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    q3 = (psi - q1 - q2 + math.pi) % (2 * math.pi) - math.pi
    if abs(q1) > SH_LIM or abs(q3) > WP_LIM:
        return None
    return q1, q2, q3


# ----------------------------------------------------------------------------------------- perception thread
class Seen:
    """Camera + hand tracker (+ object check) in a thread; the 60 Hz control loop reads the newest result."""

    def __init__(self):
        self.cam = RC.Camera(args.camera)
        self.trk = HT.HandTracker()
        self.obj = HT.ObjectInHand() if args.grasp else None
        self.hand, self.t_hand, self.rgb, self.fps, self.run = None, 0.0, None, 0.0, True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        last, tp = -1, time.time()
        while self.run:
            if self.cam.n == last:
                time.sleep(0.003); continue
            last = self.cam.n
            rgb, t = self.cam.latest()
            h = self.trk(rgb)
            if self.obj is not None:
                self.obj.update(rgb, h)
            self.rgb = rgb
            if h is not None:
                self.hand, self.t_hand = h, t
            now = time.time(); self.fps = 0.9 * self.fps + 0.1 / max(now - tp, 1e-3); tp = now

    def close(self):
        self.run = False; time.sleep(0.05); self.cam.close()
        if self.obj:
            self.obj.close()


TAN_H = (HT.W / 2) / HT.focal_px()                         # tan(half view), both axes (square pixels)


def ang(offset):
    return math.atan(offset * TAN_H)


def ramp(cur, want, up, down, dt):
    """Rate-limit a speed: faster changes allowed toward backing away (down) than toward approaching (up)."""
    lim = (down if want < cur else up) * dt
    return cur + max(-lim, min(lim, want - cur))


# ----------------------------------------------------------------------------------------- main
if not args.dry_run and not args.follower_port:
    ap.error('give --follower_port (ls -l /dev/serial/by-id/), or --dry_run')

import cv2                                                                # noqa: E402
fol = None if args.dry_run else FA.Follower(port=args.follower_port)
guard = None if args.dry_run else RC.Guard(fol.bus, args.min_volt)
seen = Seen()
win = RC.Window('hand follow (SPACE start / pause, O open, Q quit)')
dt, why = 1.0 / 60, None
mode, status = 'PAUSED', 'SPACE = move to the start pose'
v = turn = tilt = 0.0
d_ema, close_since, shut_t, started, goal_prev = None, None, None, False, None
import collections, json                                                 # noqa: E402
REC = collections.deque(maxlen=300)              # flight recorder: the last 5 s (60 Hz), dumped on every stop
t_draw = 0.0

def move_to(goal, target, speed=15.0, show=True):
    """Slow joint move, all joints together, the furthest at `speed` deg/s, smooth start / stop. Returns the target."""
    tgt = RC.clamp(fol, target) if fol else dict(target)
    span = max(max(abs(math.degrees(tgt[n] - goal[n])) for n in RC.NAMES[:5]) / speed,
               abs(tgt['gripper.pos'] - goal['gripper.pos']) / 0.03, 0.5)
    g0, t0 = dict(goal), time.time()
    while time.time() - t0 < span:
        s = 0.5 - 0.5 * math.cos(math.pi * (time.time() - t0) / span)
        g = {n: g0[n] + (tgt[n] - g0[n]) * s for n in RC.NAMES}
        if fol:
            fol.bus.write_goals(fol.ticks(g))
            stop = guard.check(g, fol.state(), time.time())
            if stop:
                raise RuntimeError(stop)
        if show and seen.rgb is not None and not win.closed:
            win.show(seen.rgb)
        time.sleep(dt)
    if fol:
        fol.bus.write_goals(fol.ticks(tgt))
    return tgt


try:
    if fol:
        RC.configure(fol.bus, args.torque, args.gripper_torque)
        goal = RC.torque_on_here(fol)
    else:
        goal = dict(START)
    x, y, psi = fk(goal)
    sign = 1.0 if goal['elbow.pos'] >= 0 else -1.0
    pitch, grip = goal['wrist_pitch.pos'], goal['gripper.pos']
    if fol:
        print('torque ON: moving slowly to the NEUTRAL pose (straight, gripper level)...', flush=True)
        goal = move_to(goal, NEUTRAL)
    print('at NEUTRAL, PAUSED. SPACE in the window or here: move to the start pose and follow. Q quits.' if fol else
          'DRY RUN: the arm does not move.', flush=True)
    with RC.Keys() as keys:
        while True:
            tick = time.time()
            k = keys.get() or win.key()
            if k == 'q' or win.closed:
                why = 'Q'; break
            if k in (' ', 'space'):
                if not started:
                    tgt = move_to(goal, START)             # slow joint move to the follow start pose
                    goal = goal_prev = tgt; x, y, psi = fk(goal); sign = 1.0 if goal['elbow.pos'] >= 0 else -1.0
                    pitch, grip = goal['wrist_pitch.pos'], goal['gripper.pos']
                    started, mode = True, 'FOLLOW'
                else:
                    mode = 'PAUSED' if mode != 'PAUSED' else 'FOLLOW'
            if k == 'o' and mode in ('HOLDING', 'CLOSING'):
                grip, mode, close_since, shut_t = GRIP_OPEN, 'FOLLOW', None, None

            h, age = seen.hand, time.time() - seen.t_hand
            holding_obj = bool(seen.obj and seen.obj.holding)
            want_v = want_turn = want_tilt = 0.0
            if mode == 'FOLLOW':
                if h is None or age > 0.3:
                    status = 'NO HAND: holding still'
                    d_ema = None
                else:
                    grasping = args.grasp and holding_obj
                    target = args.grasp_dist if grasping else args.safe
                    d_ema = h.dist_m if d_ema is None else 0.7 * d_ema + 0.3 * h.dist_m
                    d = min(d_ema, h.dist_m)                       # a sudden "closer" reading acts at once
                    e = d - target
                    if e < -args.band:
                        want_v = -min(args.back_speed, 1.5 * (-e))
                    elif e > args.band:
                        want_v = min(args.fwd_speed, 1.0 * (e - args.band))     # full follow speed from ~8 cm too far
                    ox = -h.offset[0] if args.flip_x else h.offset[0]
                    oy = -h.offset[1] if args.flip_y else h.offset[1]
                    aim_y = 0.35 if grasping else 0.0              # mode 2: palm low = the object between the jaws
                    ex, ey = ang(ox), ang(oy - aim_y)
                    if abs(ex) > math.radians(2):
                        want_turn = -max(-1, min(1, 2.0 * ex / math.radians(args.turn_speed))) * math.radians(args.turn_speed)
                    if abs(ey) > math.radians(2):
                        want_tilt = max(-1, min(1, 2.0 * ey / math.radians(args.pitch_speed))) * math.radians(args.pitch_speed)
                    status = (f'{"OBJECT: coming in" if grasping else "keeping distance"}  hand ~{h.dist_m * 100:.0f} cm '
                              f'(keep {target * 100:.0f})')
                    if grasping:
                        grip = GRIP_OPEN
                        b = seen.obj.box
                        if b is not None and grip >= GRIP_OPEN - 1e-6:
                            bc = (b[0] + b[2]) / 2 / HT.W - 0.5
                            low_big = b[3] > 0.6 * HT.H and (b[3] - b[1]) > 0.3 * HT.H and abs(bc) < 0.15
                            close_since = (close_since or tick) if low_big else None
                            if close_since and tick - close_since > 0.5:
                                mode, grip, shut_t = 'CLOSING', GRIP_SHUT, tick
                    elif args.grasp:
                        grip = 0.01; close_since = None
            if mode == 'CLOSING':
                status = 'closing the jaws'
                if tick - shut_t > 1.0:
                    jaw = fol.state()['gripper.pos'] if fol else 0.03
                    if jaw > 0.005:
                        mode, status = 'HOLDING', f'HOLDING (jaws {jaw * 1000:.0f} mm). O = open'
                    else:
                        mode, grip = 'FOLLOW', GRIP_OPEN                     # closed on nothing: open, go on
            if mode in ('PAUSED', 'HOLDING') and started:
                status = status if mode == 'HOLDING' else 'PAUSED (SPACE resumes)'

            # speeds: approach / turns ramp gently, backing away ramps fast
            v = ramp(v, want_v, 0.5, 1.0, dt)
            turn = ramp(turn, want_turn, math.radians(120), math.radians(120), dt)
            tilt = ramp(tilt, want_tilt, math.radians(80), math.radians(80), dt)
            if started:
                nx, ny = x + v * math.cos(psi) * dt, y + v * math.sin(psi) * dt
                sol = ik(nx, ny, psi, sign)
                if sol is None:                                    # can't move that way: stop the distance motion
                    if v < 0 and h is not None and h.dist_m < args.safe - args.band:
                        status = 'TOO CLOSE: the arm cannot back away further, move your hand away'
                    v = 0.0
                else:
                    x, y = nx, ny
                # the whole arm swings round the shoulder toward the heading (radius kept): the wrist pan stays near the
                # middle of its range, so backing away stays possible after a big turn
                r, phi = math.hypot(x, y), math.atan2(y, x)
                dphi = max(-SWING * dt, min(SWING * dt, (psi - phi + math.pi) % (2 * math.pi) - math.pi))
                if abs(dphi) > 1e-5 and ik(r * math.cos(phi + dphi), r * math.sin(phi + dphi), psi, sign) is not None:
                    x, y = r * math.cos(phi + dphi), r * math.sin(phi + dphi)
                npsi = psi + turn * dt
                if ik(x, y, npsi, sign) is None or abs(npsi) > math.radians(args.heading_max):
                    turn = 0.0
                else:
                    psi = npsi
                pitch = max(PITCH_MIN, min(math.radians(args.pitch_max), pitch + tilt * dt))
                q1, q2, q3 = ik(x, y, psi, sign)
                goal = {'shoulder.pos': q1, 'elbow.pos': q2, 'wrist_pan.pos': q3, 'wrist_pitch.pos': pitch,
                        'wrist_roll.pos': 0.0, 'gripper.pos': grip}
                goal = goal_prev = RC.step_toward(goal_prev, goal, dt, args.max_speed)    # never a jump, whatever the IK did
                if fol:
                    goal = RC.clamp(fol, goal)
                    fol.bus.write_goals(fol.ticks(goal))
            if fol:
                now_q = fol.state()
                hh = seen.hand if time.time() - seen.t_hand < 0.3 else None
                REC.append(dict(t=round(tick, 3), mode=mode, goal={n: round(goal[n], 4) for n in RC.NAMES},
                                now={n: round(now_q[n], 4) for n in RC.NAMES}, v=round(v, 3), tilt=round(tilt, 3),
                                hand=None if hh is None else dict(d=round(hh.dist_m, 3), ox=round(hh.offset[0], 3),
                                                                  oy=round(hh.offset[1], 3))))
                stop = guard.check(goal, now_q, tick)
                if stop:
                    raise RuntimeError(stop)

            if tick - t_draw > 1 / 15 and seen.rgb is not None:
                t_draw = tick
                bgr = cv2.cvtColor(seen.rgb, cv2.COLOR_RGB2BGR)
                HT.draw(bgr, h if age < 0.3 else None, seen.obj, f'{mode}: {status}')
                cv2.putText(bgr, f'{RC.fmt(goal)}   cam {seen.fps:.0f} fps' + (f'   {guard.health}' if guard else ''),
                            (8, HT.H - 10), 0, 0.42, (255, 255, 0), 1)
                win.show(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
            time.sleep(max(0.0, dt - (time.time() - tick)))
except KeyboardInterrupt:
    why = 'Ctrl+C'
except RuntimeError as e:
    why = str(e)
finally:
    if REC:
        out = os.path.join(HERE, '..', 'outputs', 'hand_follow'); os.makedirs(out, exist_ok=True)
        fn = os.path.join(out, time.strftime('stop_%Y%m%d_%H%M%S.json'))
        json.dump(list(REC), open(fn, 'w'))
        print(f'last {len(REC) / 60:.1f} s saved to {os.path.normpath(fn)}. Every 0.5 s (deg; hand cm, offset):')
        t_end = REC[-1]['t']
        for r in list(REC)[::30]:
            hd = r['hand']
            print(f"  {r['t'] - t_end:+5.1f}s {r['mode']:8s} pitch goal {math.degrees(r['goal']['wrist_pitch.pos']):+6.1f} "
                  f"now {math.degrees(r['now']['wrist_pitch.pos']):+6.1f} | sh {math.degrees(r['now']['shoulder.pos']):+6.1f} "
                  f"el {math.degrees(r['now']['elbow.pos']):+6.1f} wp {math.degrees(r['now']['wrist_pan.pos']):+6.1f} | "
                  + ('no hand' if hd is None else f"hand {hd['d'] * 100:.0f} cm x {hd['ox']:+.2f} y {hd['oy']:+.2f}"), flush=True)
    parked = False
    if fol and why in ('Q', 'Ctrl+C'):            # normal end: back to NEUTRAL and HOLD it (torque stays on)
        try:
            print(f'\n{why}: moving slowly back to the NEUTRAL pose...', flush=True)
            move_to(fol.state(), NEUTRAL, show=False)
            parked = True
            print('at NEUTRAL, torque ON (holding). Switch the servo power off to release it.', flush=True)
        except (Exception, KeyboardInterrupt) as e:
            why = f'{why}, then the move to neutral failed ({e})'
    seen.close()
    win.close()
    if fol:
        if not parked:                             # a fault (blocked, hot, low supply): hold where it is, no move
            RC.safe_stop(fol, why, args.keep_torque)
        fol.close()
