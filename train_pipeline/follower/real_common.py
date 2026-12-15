"""Shared by record_real.py and run_policy_real.py: the wrist camera, keyboard keys, servo setup, command limits and the
safety checks (the same rules as teleop_real.py, which keeps its own copy: it is tested on the arm).

Real-arm datasets have 6 joints, no lift (the lift is not built; the arm stands at a fixed height):
    shoulder.pos elbow.pos wrist_pan.pos wrist_pitch.pos wrist_roll.pos gripper.pos   (rad; gripper m, 0 .. 0.09)
and the wrist camera, observation.images.wrist (640 x 360 RGB), at 30 fps; optionally (2026-12-15) a fixed scene camera
on the mast, observation.images.scene (640 x 360 RGB).
"""
import math, os, select, sys, termios, threading, time, tty

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..', 'leader'))
import follower_arm as FA                                                 # noqa: E402

FPS = 30
NAMES = [n for _, _, n, _ in FA.JOINTS]
WRIST_KEY = 'observation.images.wrist'
SCENE_KEY = 'observation.images.scene'
IMG_W, IMG_H = 640, 360
ROBOT_TYPE = 'scara_mono_real_arm'
LAG_DEG, LAG_S, HOT_C = 25.0, 1.0, 65
GRIP_SPEED = 0.10                                   # m/s (both jaws)


def features(scene=False):
    img = {'dtype': 'video', 'shape': (IMG_H, IMG_W, 3), 'names': ['height', 'width', 'channel']}
    f = {'observation.state': {'dtype': 'float32', 'shape': (len(NAMES),), 'names': NAMES},
         'action': {'dtype': 'float32', 'shape': (len(NAMES),), 'names': NAMES},
         WRIST_KEY: dict(img)}
    if scene:
        f[SCENE_KEY] = dict(img)
    return f


# ------------------------------------------------------------------------------------------------ camera
# Fixed picture settings (2026-12-14, the wrist "HD USB Camera"; measured on the 640 x 360 picture the policy sees):
# - 1920 x 1080 MJPG (30 fps), NOT 1280 x 720: the 720p mode is a crop of the middle of the sensor (narrower view, the
#   jaws at the very bottom edge) and caps the exposure at ~10 ms (60 fps), so it needs more gain = more noise.
# - manual exposure 20 ms (300 drops the camera to 26 fps), gain 40, gamma 100 (130 looked grey and washed out),
#   white balance fixed at 4600 K: mean ~93 / 255, noise ~2.5 levels (720p: 3-4), few blown-out pixels.
# - auto exposure / white balance would change the colours as the arm moves (bad for a policy); the camera came with
#   gain 90 + brightness -30 (16 % blown out, grainy).
# Re-tune the gain if the light changes, and keep the SAME values for recording and testing. Applied with v4l2-ctl
# every time the camera opens (they reset on re-plug).
CAM_CTRLS = dict(auto_exposure=1, exposure_time_absolute=200, gain=40, white_balance_automatic=0,
                 white_balance_temperature=4600, brightness=0, contrast=32, saturation=60, gamma=100, sharpness=2,
                 backlight_compensation=0, power_line_frequency=1, exposure_dynamic_framerate=0)
CAM_SIZE = (1920, 1080)


def apply_ctrls(dev, ctrls=CAM_CTRLS):
    """Set the camera's picture settings (v4l2-ctl; unknown controls are skipped with a note)."""
    import subprocess
    path = f'/dev/video{dev}' if str(dev).isdigit() else dev
    # order matters: manual modes first, then the values they unlock
    for k, v in sorted(ctrls.items(), key=lambda kv: kv[0] not in ('auto_exposure', 'white_balance_automatic')):
        r = subprocess.run(['v4l2-ctl', '-d', path, f'--set-ctrl={k}={v}'], capture_output=True, text=True)
        if r.returncode:
            print(f'  camera: could not set {k}={v} ({r.stderr.strip()[:60]})', flush=True)


# The SCENE camera (any USB camera on the mast, 2026-12-15): its controls are not known in advance, so its own auto
# exposure / white balance run for a moment, then lock_auto() fixes them at the values they settled on (a fixed camera
# with auto settings would change the colours as the arm moves through the view). record_real.py saves the locked values
# in <dataset>/meta/cameras.json; run_policy_real.py --dataset puts the same values back.
# Control names differ between kernels / cameras: both spellings are tried.
_AUTO = [('auto_exposure', 1, 'exposure_time_absolute'), ('exposure_auto', 1, 'exposure_absolute'),
         ('white_balance_automatic', 0, 'white_balance_temperature'),
         ('white_balance_temperature_auto', 0, 'white_balance_temperature')]


def get_ctrls(dev):
    """All of the camera's current control values {name: int} (v4l2-ctl --list-ctrls)."""
    import re, subprocess
    path = f'/dev/video{dev}' if str(dev).isdigit() else dev
    out = subprocess.run(['v4l2-ctl', '-d', path, '--list-ctrls'], capture_output=True, text=True).stdout
    return {m.group(1): int(m.group(2)) for m in re.finditer(r'^\s*(\w+)\s+0x\w+ \(\w+\)\s*:.*?value=(-?\d+)', out, re.M)}


def lock_auto(dev):
    """Switch the camera's auto exposure / white balance off at the values they have now. Returns the locked controls
    ({} if the camera has no such controls: then it is left as it is)."""
    have = get_ctrls(dev)
    locked = {}
    for auto, manual_val, value in _AUTO:
        if auto in have and value in have and value not in locked:
            locked[auto] = manual_val; locked[value] = have[value]
    for k in ('gain', 'brightness', 'contrast', 'saturation', 'gamma', 'sharpness', 'backlight_compensation',
              'power_line_frequency'):
        if k in have:
            locked[k] = have[k]
    if 'exposure_dynamic_framerate' in have:
        locked['exposure_dynamic_framerate'] = 0
    if locked:
        apply_ctrls(dev, locked)
    return locked


class Camera:
    """A USB (UVC) camera read in a thread; latest() = the newest frame as 360 x 640 x 3 RGB uint8 + its time."""

    def __init__(self, dev, width=CAM_SIZE[0], height=CAM_SIZE[1], fps=30, ctrls=CAM_CTRLS, lock_after=0.0, name=''):
        """ctrls: picture settings applied before opening (None = the camera's own). lock_after > 0: let the camera's
        auto exposure / white balance settle that many seconds, then lock them (self.locked = the values)."""
        import cv2
        self.cv2 = cv2
        if ctrls:
            apply_ctrls(dev, ctrls)
        src = int(dev) if str(dev).isdigit() else dev
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise SystemExit(f'cannot open camera {dev} (ls /dev/v4l/by-id/; v4l2-ctl --list-devices)')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width); self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.frame, self.t, self.n, self.run = None, 0.0, 0, True
        self.th = threading.Thread(target=self._loop, daemon=True); self.th.start()
        t0 = time.time()
        while self.frame is None:
            if time.time() - t0 > 5:
                raise SystemExit(f'camera {dev} gives no frames')
            time.sleep(0.05)
        got = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        print(f'{name or "camera"} {dev}: {got[0]} x {got[1]} -> {IMG_W} x {IMG_H}', flush=True)
        self.locked = {}
        if lock_after > 0:
            print(f'  letting its auto exposure / white balance settle {lock_after:.0f} s, then locking them ...', flush=True)
            time.sleep(lock_after)
            target = self._mean(1.0)                     # brightness the camera's auto mode chose
            self.locked = lock_auto(dev)
            self._match_exposure(dev, target)
            print(f'  locked: {self.locked}' if self.locked else '  (no exposure / white balance controls: left on auto)',
                  flush=True)
        if abs(got[0] / got[1] - IMG_W / IMG_H) > 0.02:
            print(f'  NOTE: not 16:9, the picture is centre-cropped to 16:9 first', flush=True)

    def _mean(self, secs):
        """Average brightness (0..255) of the frames over secs."""
        vals, t0, last = [], time.time(), -1
        while time.time() - t0 < secs:
            if self.n != last and self.frame is not None:
                last = self.n; vals.append(float(self.frame.mean()))
            time.sleep(0.02)
        return sum(vals) / max(len(vals), 1)

    def _match_exposure(self, dev, target):
        """Many UVC cameras report a stale exposure while on auto: after locking, step the exposure until the picture is
        as bright as auto made it (within 5 %)."""
        key = next((k for k in ('exposure_time_absolute', 'exposure_absolute') if k in self.locked), None)
        if key is None or target < 5:
            return
        lo, hi = 1, 300                                  # 100 us units: over 30 ms the camera drops below 30 fps
        for _ in range(8):
            time.sleep(0.3)
            now = self._mean(0.4)
            if abs(now - target) < 0.05 * target or now < 1:
                break
            exp = int(max(lo, min(hi, round(self.locked[key] * (target / now)))))
            if exp == self.locked[key]:
                break
            self.locked[key] = exp
            apply_ctrls(dev, {key: exp})
        print(f'  brightness auto {target:.0f}, locked {self._mean(0.4):.0f} (exposure {self.locked[key]})', flush=True)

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


class Window:
    """A plain picture window with Tkinter (lerobot_env's OpenCV is the headless build: cv2.imshow can't open windows).
    show(rgb) draws a frame (call it from the main loop); key() = the last key pressed IN THE WINDOW (or None);
    closed = True once the window's X was clicked."""

    def __init__(self, title='wrist', size=(IMG_W, IMG_H)):
        import tkinter as tk
        from PIL import Image, ImageTk
        self.tk, self.Image, self.ImageTk = tk, Image, ImageTk
        self.root = tk.Tk(); self.root.title(title)
        self.label = tk.Label(self.root); self.label.pack()
        self.size, self.keys, self.closed, self._img = size, [], False, None
        self.root.bind('<Key>', lambda e: self.keys.append(e.char.lower() if e.char else e.keysym.lower()))
        self.root.protocol('WM_DELETE_WINDOW', self._close)

    def _close(self):
        self.closed = True

    def show(self, rgb):
        if self.closed:
            return
        im = self.Image.fromarray(rgb)
        if im.size != self.size:
            im = im.resize(self.size)
        self._img = self.ImageTk.PhotoImage(im)               # keep a reference, or Tk shows nothing
        self.label.configure(image=self._img)
        self.root.update()

    def key(self):
        return self.keys.pop(0) if self.keys else None

    def close(self):
        try:
            self.root.destroy()
        except Exception:
            pass


class Preview:
    """Optional window with the camera pictures side by side (what the policy sees) and a status line."""

    def __init__(self, on, n=1):
        self.on = on
        if on:
            import cv2
            self.cv2, self.win = cv2, Window('wrist' if n == 1 else 'wrist | scene', (IMG_W * n, IMG_H))

    def show(self, rgb, text, color=(255, 255, 255), *more):
        if not self.on or rgb is None:
            return
        import numpy as np
        im = np.hstack([rgb] + [m if m is not None else np.zeros_like(rgb) for m in more]) if more else rgb.copy()
        self.cv2.putText(im, text, (8, 24), self.cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        self.cv2.putText(im, text, (8, 24), self.cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 1)
        self.win.show(im)

    def close(self):
        if self.on:
            self.win.close()


# ------------------------------------------------------------------------------------------------ keys
class Keys:
    """Single key presses from the terminal without Enter (context manager)."""

    def __enter__(self):
        self.tty = sys.stdin.isatty()                # no terminal (started from a script): no keys, Ctrl+C / kill only
        if self.tty:
            self.fd = sys.stdin.fileno(); self.old = termios.tcgetattr(self.fd); tty.setcbreak(self.fd)
        return self

    def __exit__(self, *a):
        if self.tty:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def get(self):
        if self.tty and select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1).lower()
        return None


# ------------------------------------------------------------------------------------------------ arm
PITCH_TORQUE = 90.0     # % (2026-12-14): with the wrist camera on the tilt part, 50 % stalled the pitch at +20 deg below
                        # level (5.4 V supply); it is the one joint lifting the gripper + camera against gravity


def configure(bus, torque=50.0, gripper_torque=40.0, pitch_torque=PITCH_TORQUE):
    """Servo gains + torque limits (teleop_real.py's): LeRobot SO-100 follower gains, the gripper's protections."""
    for j, sid, _, lim in FA.JOINTS:
        bus.write(sid, 'p', 16); bus.write(sid, 'd', 32); bus.write(sid, 'i', 0)
        bus.write(sid, 'accel', 100)
        pct = gripper_torque if lim is None else (max(torque, pitch_torque) if j == 'wrist_pitch' else torque)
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
