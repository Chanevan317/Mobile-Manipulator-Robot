"""The real follower (SCARA) arm: its 6 STS3215 C001 servos on the Waveshare bus board, in SI units (rad, gripper m).

Plain Python + scservo_sdk (feetech-servo-sdk), like leader/leader_arm.py: runs in env_isaaclab and lerobot_env.

Servo ids = the leader's (leader_arm.JOINTS): 1 shoulder, 2 elbow, 3 wrist pan, 4 wrist pitch, 5 wrist roll, 6 gripper.
Set them with train_pipeline/follower/setup_ids.py (one servo connected at a time).

Angles (calibrate.py): each servo's Homing_Offset is written so the arm's ZERO POSE reads 2048 (the middle of 0..4095);
the gripper's offset puts the MIDDLE of its jaw travel at 2048. So no joint's travel crosses the encoder seam
(4095 -> 0): a goal across it would make the servo turn the long way round. Each servo also gets Min / Max_Position_Limit
= its URDF limit (+ MARGIN_DEG), so the servo itself refuses anything further, whatever the software sends.
    angle (rad) = sign * (present - zero) * 2 pi / 4096          gripper (m) = sign * (present - closed) / open_ticks * 0.09
Gripper: rack and pinion, pinion pitch radius 12 mm (arm.PIN_R): each jaw 12 mm per rad, 45 mm (215 deg) fully open.

    python train_pipeline/follower/follower_arm.py --selftest      # the maths + the seam / limit logic, no hardware
"""
import json, math, os, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
CALIB_DIR = HERE / 'calibration'
DEFAULT_NAME = 'follower_mono'
BAUD = 1_000_000
TICKS = 4096
MID = 2048
MARGIN_DEG = 3.0              # servo position limits this far past the URDF limit (the software clamps at the URDF limit)
GRIPPER_MAX_M = 0.09          # both jaws, fully open (URDF 2 x 0.045)
GRIP_OPEN_MARGIN_DEG = 10.0   # open limit this far INSIDE the hard open stop (2026-12-11: the real stop is ~183 deg from
                              # closed, not 215; a test drove into it). The closed end keeps MARGIN_DEG past closed (grip squeeze).
PIN_R_MM = 12.0               # arm.PIN_R: 24 T module 1 pinion
OPEN_DEG_EXPECTED = math.degrees(45.0 / PIN_R_MM)       # 215 deg of servo for 45 mm per jaw

# joint, servo id, command name (train_pipeline/common.py), URDF limits deg (prototype_mono_arm; gripper: None)
JOINTS = [
    ('shoulder',    1, 'shoulder.pos',    (-115.0, 115.0)),
    ('elbow',       2, 'elbow.pos',       (-125.0, 125.0)),
    ('wrist_pan',   3, 'wrist_pan.pos',   (-122.0, 122.0)),
    ('wrist_pitch', 4, 'wrist_pitch.pos', (-15.0, 115.0)),
    ('wrist_roll',  5, 'wrist_roll.pos',  (-120.0, 120.0)),
    ('gripper',     6, 'gripper.pos',     None),
]

# STS3215 control table (lerobot.motors.feetech.tables: STS_SMS_SERIES_CONTROL_TABLE)
A = dict(min_lim=(9, 2), max_lim=(11, 2), max_torque=(16, 2), p=(21, 1), d=(22, 1), i=(23, 1), prot_current=(28, 2),
         homing=(31, 2), overload=(36, 1), torque=(40, 1), accel=(41, 1), goal=(42, 2), torque_lim=(48, 2), lock=(55, 1),
         pos=(56, 2), load=(60, 2), volt=(62, 1), temp=(63, 1), moving=(66, 1), current=(69, 2))


def _decode(v, bit):
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


def _encode(v, bit):
    return ((1 << bit) | (-v)) if v < 0 else v


def ticks_per_deg():
    return TICKS / 360.0


# --------------------------------------------------------------------------------------------- servo bus
class Bus:
    """The six servos on one serial port."""

    def __init__(self, port, ids=tuple(j[1] for j in JOINTS), baud=BAUD):
        import scservo_sdk as scs
        self.scs, self.ids = scs, list(ids)
        self.port = scs.PortHandler(port)
        self.pkt = scs.PacketHandler(0)
        if not self.port.openPort():
            raise SystemExit(f'cannot open {port} (plugged in? permission: sudo chmod 666 {port}, or add yourself to dialout)')
        self.port.setBaudRate(baud)
        missing = [i for i in self.ids if self.pkt.ping(self.port, i)[1] != scs.COMM_SUCCESS]
        if missing:
            raise SystemExit(f'no answer from servo id(s) {missing} on {port} at {baud} baud: check the power supply, '
                             f'the cables, and the ids (setup_ids.py)')
        self.reader = scs.GroupSyncRead(self.port, self.pkt, A['pos'][0], 2)
        for i in self.ids:
            self.reader.addParam(i)

    # single registers
    def write(self, sid, reg, v, bit=None):
        addr, n = A[reg]
        v = _encode(int(v), bit) if bit is not None else int(v)
        for _ in range(3):
            res, err = (self.pkt.write1ByteTxRx if n == 1 else self.pkt.write2ByteTxRx)(self.port, sid, addr, v)
            if res == self.scs.COMM_SUCCESS:
                return
        raise IOError(f'servo {sid}: writing {reg} failed')

    def read(self, sid, reg, bit=None):
        addr, n = A[reg]
        for _ in range(3):
            v, res, err = (self.pkt.read1ByteTxRx if n == 1 else self.pkt.read2ByteTxRx)(self.port, sid, addr)
            if res == self.scs.COMM_SUCCESS:
                return _decode(v, bit) if bit is not None else v
        raise IOError(f'servo {sid}: reading {reg} failed')

    def write_eeprom(self, sid, reg, v, bit=None):
        """EEPROM registers (ids, homing, limits, protections): torque off, unlock, write, lock."""
        self.write(sid, 'torque', 0); self.write(sid, 'lock', 0)
        self.write(sid, reg, v, bit)
        self.write(sid, 'lock', 1)

    # all servos
    def torque(self, on, ids=None):
        for i in ids or self.ids:
            self.write(i, 'torque', 1 if on else 0)

    def read_pos(self, tries=3):
        """{id: present position} (0..4095 after calibration; may read slightly outside near the limits)"""
        for _ in range(tries):
            if self.reader.txRxPacket() == self.scs.COMM_SUCCESS:
                return {i: _decode(self.reader.getData(i, A['pos'][0], 2), 15) for i in self.ids}
        raise IOError('servo read failed 3 times in a row')

    def read_avg(self, n=15):
        acc = {i: 0.0 for i in self.ids}
        for _ in range(n):
            for i, r in self.read_pos().items():
                acc[i] += r
            time.sleep(0.01)
        return {i: v / n for i, v in acc.items()}

    def write_goals(self, goals):
        """{id: ticks}: one sync write."""
        sw = self.scs.GroupSyncWrite(self.port, self.pkt, A['goal'][0], 2)
        for i, t in goals.items():
            t = int(round(t))
            sw.addParam(i, [t & 0xFF, (t >> 8) & 0xFF])
        if sw.txPacket() != self.scs.COMM_SUCCESS:
            raise IOError('goal write failed')

    def status(self, sid):
        return dict(temp=self.read(sid, 'temp'), volt=self.read(sid, 'volt') / 10.0, load=self.read(sid, 'load', 10) / 10.0)

    def close(self):
        self.port.closePort()


# ------------------------------------------------------------------------------------------ calibration
def calib_path(name=DEFAULT_NAME):
    return CALIB_DIR / f'{name}.json'


def load_calibration(name=DEFAULT_NAME):
    p = calib_path(name)
    if not p.is_file():
        raise SystemExit(f'{p}: no calibration yet: run train_pipeline/follower/calibrate.py first')
    return json.loads(p.read_text())


def homing_for(raw_ref):
    """Homing_Offset that makes a raw (offset 0) reading of raw_ref read MID (present = raw - offset), within +-2047."""
    off = (raw_ref - MID + TICKS // 2) % TICKS - TICKS // 2       # nearest equivalent in -2048..2047
    return max(-2047, min(2047, int(round(off))))


def limits_ticks(cal, j, lim):
    """(min, max) servo position limits for joint j (present-frame ticks)."""
    c = cal['joints'][j]
    if lim is None:                                               # gripper: closed .. fully open (+ margin)
        a = c['closed'] - c['sign'] * MARGIN_DEG * ticks_per_deg()
        b = c['closed'] + c['sign'] * (c['open_ticks'] - GRIP_OPEN_MARGIN_DEG * ticks_per_deg())   # stay off the open stop
    else:
        a = c['zero'] + c['sign'] * (lim[0] - MARGIN_DEG) * ticks_per_deg()
        b = c['zero'] + c['sign'] * (lim[1] + MARGIN_DEG) * ticks_per_deg()
    lo, hi = sorted((a, b))
    return max(0, int(math.floor(lo))), min(TICKS - 1, int(math.ceil(hi)))


class Follower:
    """state() -> {name: rad | m};  ticks(cmd) -> {id: goal}, clamped to the URDF limits."""

    def __init__(self, port=None, name=DEFAULT_NAME, bus=None, calib=None):
        self.cal = calib or load_calibration(name)
        port = port or os.environ.get('FOLLOWER_PORT') or self.cal.get('port')
        self.bus = bus or Bus(port)
        if bus is None:
            now = {i: self.bus.read(i, 'homing', 11) for i in self.bus.ids}
            was = {int(k): v for k, v in self.cal['homing_offsets'].items()}
            changed = [i for i in now if now[i] != was.get(i)]
            if changed:
                raise SystemExit(f'servo homing offsets changed since calibration (ids {changed}): was lerobot-calibrate '
                                 f'run on this arm, or a servo swapped? Calibrate again with follower/calibrate.py.')

    def to_si(self, pos):
        out = {}
        for j, sid, name, lim in JOINTS:
            c = self.cal['joints'][j]
            if lim is None:
                out[name] = c['sign'] * (pos[sid] - c['closed']) / c['open_ticks'] * GRIPPER_MAX_M
            else:
                out[name] = math.radians(c['sign'] * (pos[sid] - c['zero']) / ticks_per_deg())
        return out

    def state(self):
        return self.to_si(self.bus.read_pos())

    def ticks(self, cmd):
        out = {}
        for j, sid, name, lim in JOINTS:
            if name not in cmd:
                continue
            c = self.cal['joints'][j]
            if lim is None:
                f = min(max(cmd[name] / GRIPPER_MAX_M, 0.0), 1.0)
                f_open = 1.0 - GRIP_OPEN_MARGIN_DEG * ticks_per_deg() / c['open_ticks']   # usable open end
                out[sid] = c['closed'] + c['sign'] * min(f, f_open) * c['open_ticks']
            else:
                d = min(max(math.degrees(cmd[name]), lim[0]), lim[1])
                out[sid] = c['zero'] + c['sign'] * d * ticks_per_deg()
        return out

    def close(self):
        self.bus.close()


# ------------------------------------------------------------------------------------------- self-test
class FakeServoBus:
    """Simulated servos: a raw angle per servo, homing offsets, position limits, goals reached at once."""

    def __init__(self, raw):
        self.ids = [j[1] for j in JOINTS]
        self.raw = dict(raw); self.reg = {i: dict(homing=0, min_lim=0, max_lim=4095, torque=0) for i in self.ids}

    def write(self, sid, reg, v, bit=None):
        self.reg[sid][reg] = v

    write_eeprom = write

    def read(self, sid, reg, bit=None):
        return self.reg[sid].get(reg, 0)

    def read_pos(self):
        return {i: (self.raw[i] - self.reg[i]['homing']) % TICKS for i in self.ids}

    def write_goals(self, goals):
        for i, t in goals.items():
            r = self.reg[i]
            if not r['min_lim'] <= t <= r['max_lim']:
                raise ValueError(f'servo {i}: goal {t:.0f} outside its limits {r["min_lim"]}..{r["max_lim"]}')
            self.raw[i] = (t + r['homing']) % TICKS


def selftest():
    ok = True

    def check(what, good):
        nonlocal ok
        ok &= bool(good)
        print(f'  {"ok " if good else "BAD"} {what}')

    tpd = ticks_per_deg()
    # zero pose raw readings next to the seam on purpose; gripper closed at raw 300, opens toward smaller raw (sign -1)
    zero_raw = {1: 4000, 2: 60, 3: 2048, 4: 1000, 5: 3900, 6: 300}
    sign = {1: 1, 2: -1, 3: 1, 4: 1, 5: -1, 6: -1}
    open_ticks = OPEN_DEG_EXPECTED * tpd
    fb = FakeServoBus(zero_raw)
    cal = {'homing_offsets': {}, 'joints': {}}
    for j, sid, _, lim in JOINTS:
        if lim is None:
            mid = zero_raw[sid] + sign[sid] * open_ticks / 2
            off = homing_for(mid)
            closed = (zero_raw[sid] - off) % TICKS
            cal['joints'][j] = {'id': sid, 'sign': sign[sid], 'closed': closed, 'open_ticks': open_ticks}
        else:
            off = homing_for(zero_raw[sid])
            cal['joints'][j] = {'id': sid, 'sign': sign[sid], 'zero': (zero_raw[sid] - off) % TICKS}
        fb.write_eeprom(sid, 'homing', off); cal['homing_offsets'][sid] = off
    for j, sid, _, lim in JOINTS:
        lo, hi = limits_ticks(cal, j, lim); fb.write_eeprom(sid, 'min_lim', lo); fb.write_eeprom(sid, 'max_lim', hi)
    F = Follower(bus=fb, calib=cal)
    st = F.state()
    check('zero pose reads 0 on every arm joint', all(abs(st[n]) < 1e-6 for _, _, n, l in JOINTS if l))
    check('gripper reads closed (0 m)', abs(st['gripper.pos']) < 1e-6)
    p = fb.read_pos()
    check('zero pose = 2048 on every arm joint (seam half a turn away)', all(abs(p[s] - MID) <= 1 for _, s, _, l in JOINTS if l))
    # every joint to both URDF limits and back: never crosses the seam, servo limits accept it
    try:
        for j, sid, name, lim in JOINTS:
            for v in ([math.radians(lim[0]), math.radians(lim[1]), 0.0] if lim else [GRIPPER_MAX_M, 0.0, 0.045]):
                g = F.ticks({name: v}); fb.write_goals(g)
                if not 0 <= g[sid] <= TICKS - 1:
                    raise ValueError(f'{j}: goal {g[sid]:.0f} outside 0..4095 (seam)')
                got = F.state()[name]
                if lim is None:                                    # gripper: full open stops at the usable open end
                    c = F.cal['joints'][j]
                    v = min(v, GRIPPER_MAX_M * (1 - GRIP_OPEN_MARGIN_DEG * ticks_per_deg() / c['open_ticks']))
                if abs(got - v) > 1e-3:
                    raise ValueError(f'{j}: commanded {v:.4f}, reads {got:.4f}')
        check('every joint reaches both URDF limits without crossing the seam, inside the servo limits', True)
    except ValueError as e:
        check(f'limits / seam: {e}', False)
    g = F.ticks({'elbow.pos': math.radians(160)})
    check('elbow +160 clamped to +125', abs(F.to_si({**fb.read_pos(), 2: g[2]})['elbow.pos'] - math.radians(125)) < 1e-3)
    lo, hi = limits_ticks(cal, 'elbow', (-125.0, 125.0))
    check(f'servo limits elbow {lo}..{hi} = +-128 deg around 2048', abs((hi - lo) / tpd - 256) < 1)
    print('selftest', 'PASSED' if ok else 'FAILED')
    return ok


if __name__ == '__main__':
    import sys
    if '--selftest' in sys.argv:
        sys.exit(0 if selftest() else 1)
    print(__doc__)
