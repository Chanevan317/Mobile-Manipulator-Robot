"""Shared by record_real.py and run_policy_real.py: the wrist camera, keyboard keys, servo setup, command limits and the
safety checks (the same rules as teleop_real.py, which keeps its own copy: it is tested on the arm).

Real-arm datasets have 6 joints, no lift (the lift is not built; the arm stands at a fixed height):
    shoulder.pos elbow.pos wrist_pan.pos wrist_pitch.pos wrist_roll.pos gripper.pos   (rad; gripper m, 0 .. 0.09)
and one camera, observation.images.wrist (640 x 360 RGB, as the sim's OV2710), at 30 fps.
"""
import math, os, select, sys, termios, threading, time, tty

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..', 'leader'))
import follower_arm as FA                                                 # noqa: E402

FPS = 30
NAMES = [n for _, _, n, _ in FA.JOINTS]
WRIST_KEY = 'observation.images.wrist'
IMG_W, IMG_H = 640, 360
ROBOT_TYPE = 'scara_mono_real_arm'
LAG_DEG, LAG_S, HOT_C = 25.0, 1.0, 65
GRIP_SPEED = 0.10                                   # m/s (both jaws)


def features():
    return {
        'observation.state': {'dtype': 'float32', 'shape': (len(NAMES),), 'names': NAMES},
        'action': {'dtype': 'float32', 'shape': (len(NAMES),), 'names': NAMES},
        WRIST_KEY: {'dtype': 'video', 'shape': (IMG_H, IMG_W, 3), 'names': ['height', 'width', 'channel']},
    }


# ------------------------------------------------------------------------------------------------ camera
class Camera:
    """A USB (UVC) camera read in a thread; latest() = the newest frame as 360 x 640 x 3 RGB uint8 + its time."""

    def __init__(self, dev, width=1280, height=720, fps=30):
        import cv2
        self.cv2 = cv2
        src = int(dev) if str(dev).isdigit() else dev
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise SystemExit(f'cannot open camera {dev} (ls /dev/v4l/by-id/; v4l2-ctl --list-devices)')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width); self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.frame, self.t, self.n, self.run = None, 0.0, 0, True
        self.th = threading.Thread(target=self._loop, daemon=True); self.th.start()
        t0 = time.time()
        while self.frame is None:
            if time.time() - t0 > 5:
                raise SystemExit(f'camera {dev} gives no frames')
            time.sleep(0.05)
        got = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        print(f'camera {dev}: {got[0]} x {got[1]} -> {IMG_W} x {IMG_H}', flush=True)
        if abs(got[0] / got[1] - IMG_W / IMG_H) > 0.02:
            print(f'  NOTE: not 16:9, the picture is centre-cropped to 16:9 first', flush=True)

    def _fit(self, bgr):
        h, w = bgr.shape[:2]
        if w / h > IMG_W / IMG_H + 0.02:            # too wide: crop the sides
            nw = int(round(h * IMG_W / IMG_H)); x = (w - nw) // 2; bgr = bgr[:, x:x + nw]
        elif w / h < IMG_W / IMG_H - 0.02:          # too tall: crop top / bottom
            nh = int(round(w * IMG_H / IMG_W)); y = (h - nh) // 2; bgr = bgr[y:y + nh]
        bgr = self.cv2.resize(bgr, (IMG_W, IMG_H), interpolation=self.cv2.INTER_AREA)
        return self.cv2.cvtColor(bgr, self.cv2.COLOR_BGR2RGB)

    def _loop(self):
        while self.run:
            ok, bgr = self.cap.read()
            if ok:
                self.frame, self.t, self.n = self._fit(bgr), time.time(), self.n + 1
            else:
                time.sleep(0.01)

    def latest(self):
        return self.frame, self.t

    def close(self):
        self.run = False; self.th.join(timeout=1); self.cap.release()


class Preview:
    """Optional window with the wrist picture (what the policy sees) and a status line."""

    def __init__(self, on):
        self.on = on
        if on:
            import cv2
            self.cv2 = cv2; cv2.namedWindow('wrist', cv2.WINDOW_NORMAL); cv2.resizeWindow('wrist', IMG_W, IMG_H)

    def show(self, rgb, text, color=(255, 255, 255)):
        if not self.on or rgb is None:
            return
        im = self.cv2.cvtColor(rgb, self.cv2.COLOR_RGB2BGR).copy()
        self.cv2.putText(im, text, (8, 24), self.cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        self.cv2.putText(im, text, (8, 24), self.cv2.FONT_HERSHEY_SIMPLEX, 0.6, color[::-1], 1)
        self.cv2.imshow('wrist', im); self.cv2.waitKey(1)

    def close(self):
        if self.on:
            self.cv2.destroyAllWindows()


# ------------------------------------------------------------------------------------------------ keys
class Keys:
    """Single key presses from the terminal without Enter (context manager)."""

    def __enter__(self):
        self.fd = sys.stdin.fileno(); self.old = termios.tcgetattr(self.fd); tty.setcbreak(self.fd)
        return self

    def __exit__(self, *a):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def get(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1).lower()
        return None


# ------------------------------------------------------------------------------------------------ arm
def configure(bus, torque=50.0, gripper_torque=40.0):
    """Servo gains + torque limits (teleop_real.py's): LeRobot SO-100 follower gains, the gripper's protections."""
    for j, sid, _, lim in FA.JOINTS:
        bus.write(sid, 'p', 16); bus.write(sid, 'd', 32); bus.write(sid, 'i', 0)
        bus.write(sid, 'accel', 100)
        pct = gripper_torque if lim is None else torque
        bus.write(sid, 'torque_lim', int(10 * min(max(pct, 5), 100)))
        if lim is None:
            for reg, v in (('prot_current', 250), ('overload', 25)):
                if bus.read(sid, reg) != v:
                    bus.write_eeprom(sid, reg, v)


def clamp(fol, cmd):
    """Clamp to the URDF limits the same way the goal ticks are (so the recorded action = what the servo got)."""
    return fol.to_si({**{sid: 0 for _, sid, _, _ in FA.JOINTS}, **fol.ticks(cmd)})


def step_toward(cur, target, dt, speed_deg):
    out = {}
    for j, sid, n, lim in FA.JOINTS:
        mx = (GRIP_SPEED if lim is None else math.radians(speed_deg)) * dt
        out[n] = cur[n] + max(-mx, min(mx, target[n] - cur[n]))
    return out


def reached(cur, target, deg=1.0):
    return all(abs(cur[n] - target[n]) < (0.002 if n == 'gripper.pos' else math.radians(deg)) for n in NAMES)


class Guard:
    """teleop_real.py's stop rules: a joint stuck > 25 deg behind its goal for 1 s, a servo > 65 C, supply < min_volt.
    check(goal, now, tick) returns None or the reason to stop; health = the last servo status line."""

    def __init__(self, bus, min_volt=6.0):
        self.bus, self.min_volt, self.lag_since, self.t_stat, self.k, self.health = bus, min_volt, None, 0.0, 0, ''

    def check(self, goal, now, tick):
        lagging = [n for _, _, n, lim in FA.JOINTS if lim is not None and abs(math.degrees(goal[n] - now[n])) > LAG_DEG]
        if lagging:
            self.lag_since = self.lag_since or tick
            if tick - self.lag_since > LAG_S:
                return f'{lagging} more than {LAG_DEG:.0f} deg behind its goal for {LAG_S:.0f} s (blocked?)'
        else:
            self.lag_since = None
        if tick - self.t_stat > 0.5:
            sid = FA.JOINTS[self.k % 6][1]; self.k += 1; st = self.bus.status(sid); self.t_stat = tick
            if st['temp'] >= HOT_C:
                return f'servo {sid} at {st["temp"]} C'
            if st['volt'] < self.min_volt:
                return f'supply {st["volt"]:.1f} V at servo {sid}'
            self.health = f'servo {sid}: {st["temp"]} C {st["volt"]:.1f} V'
        return None


def torque_on_here(fol):
    """Goal = where the arm is, THEN torque on: no jump."""
    now = fol.state()
    fol.bus.write_goals(fol.ticks(now)); fol.bus.torque(True)
    return clamp(fol, now)


def safe_stop(fol, why, keep_torque=False):
    try:
        fol.bus.write_goals(fol.ticks(fol.state()))
        print(f'\nSTOPPED: {why}. Holding the pose.', flush=True)
        if keep_torque:
            print('torque left ON (--keep_torque)')
        else:
            for s in (3, 2, 1):
                print(f'  torque OFF in {s} s: SUPPORT THE WRIST AND GRIPPER', flush=True); time.sleep(1)
            fol.bus.torque(False); print('  torque off')
    except Exception as e:
        print(f'!! could not stop cleanly ({e}): switch the servo power off')


def fmt(q):
    return ' '.join(f'{q[n] * 1000:5.1f}mm' if n == 'gripper.pos' else f'{math.degrees(q[n]):+6.1f}' for n in NAMES)
