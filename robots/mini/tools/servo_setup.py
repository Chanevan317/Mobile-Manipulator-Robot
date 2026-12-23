"""Bench tool for building the mini robot: servo ids and the servo positions to hold while you mesh gears / fit horns
(build guide: docs/mini_build/01_servos.md). One Waveshare board (= one bus) at a time. Plain scservo_sdk
(feetech-servo-sdk), runs in env_isaaclab or lerobot_env. NOT a driver: no calibration, no teleop.

    python tools/servo_setup.py --port /dev/ttyACM0 scan                 # which ids answer
    python tools/servo_setup.py --port /dev/ttyACM0 setid 3              # ONE servo plugged in: give it id 3
    python tools/servo_setup.py --port /dev/ttyACM0 build elbow          # hold the elbow servo at its build position
    python tools/servo_setup.py --port /dev/ttyACM0 build elbow --other  # the other end (see 'watch')
    python tools/servo_setup.py --port /dev/ttyACM0 watch elbow          # torque off, live position + direction check
    python tools/servo_setup.py --port /dev/ttyACM0 off                  # torque off on every servo

Ids (each arm on its own board, 1-7 on both; the head on its own third board, 8-9): 1 shoulder_pitch, 2 shoulder_roll,
3 elbow, 4 forearm_roll, 5 wrist_pitch, 6 wrist_pan, 7 gripper, 8 head_pan, 9 head_tilt.
Build positions (CAD/mini/arm/README.md, 'Where each servo sits'): the geared joints sit near one END of the servo's
turn, so a joint's whole range stays inside 0..4095 (the reading never jumps from 4095 to 0). Which end depends on how
the servo turns the joint, so 'watch' tells you: move the joint the way named in TOWARD and the number must go DOWN.
If it goes up, take the servo off, run 'build JOINT --other', and fit it again."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import argparse, sys, time

BAUD = 1_000_000
ADDR_ID, ADDR_LOCK, ADDR_TORQUE, ADDR_GOAL, ADDR_POS, ADDR_ACC, ADDR_SPEED = 5, 55, 40, 42, 56, 41, 46
IDS = dict(shoulder_pitch=1, shoulder_roll=2, elbow=3, forearm_roll=4, wrist_pitch=5, wrist_pan=6, gripper=7,
           head_pan=8, head_tilt=9)
# joint -> (build position, the way of moving the joint that must make the reading go DOWN, or None)
BUILD = dict(shoulder_pitch=(683, 'arm swung BACK'), shoulder_roll=(1138, 'arm swung IN toward the body'),
             elbow=(796, 'forearm swung BACK'), gripper=(2048 - 273, 'jaws CLOSING'),
             forearm_roll=(2048, None), wrist_pitch=(2048, None), wrist_pan=(2048, None),
             head_pan=(2048, None), head_tilt=(2048, None))


def open_bus(port):
    import scservo_sdk as scs
    ph = scs.PortHandler(port); pk = scs.PacketHandler(0)
    try:
        ok = ph.openPort()
    except Exception as e:
        sys.exit(f'cannot open {port}: {e}. Board plugged in? ls /dev/serial/by-id/')
    if not ok:
        sys.exit(f'cannot open {port}: plugged in? permission: sudo chmod 666 {port} (or add yourself to dialout)')
    ph.setBaudRate(BAUD)
    return scs, ph, pk


def ping_all(scs, ph, pk, top=20):
    return [i for i in range(1, top + 1) if pk.ping(ph, i)[1] == scs.COMM_SUCCESS]


def w1(scs, ph, pk, sid, addr, v):
    for _ in range(3):
        if pk.write1ByteTxRx(ph, sid, addr, v)[0] == scs.COMM_SUCCESS: return
    sys.exit(f'servo {sid}: write to register {addr} failed')


def w2(scs, ph, pk, sid, addr, v):
    for _ in range(3):
        if pk.write2ByteTxRx(ph, sid, addr, v)[0] == scs.COMM_SUCCESS: return
    sys.exit(f'servo {sid}: write to register {addr} failed')


def pos(scs, ph, pk, sid):
    for _ in range(3):
        v, r, _e = pk.read2ByteTxRx(ph, sid, ADDR_POS)
        if r == scs.COMM_SUCCESS: return v & 0x7FFF if not v & 0x8000 else -(v & 0x7FFF)
    sys.exit(f'servo {sid}: no answer')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True)
    ap.add_argument('cmd', choices=['scan', 'setid', 'build', 'watch', 'off'])
    ap.add_argument('arg', nargs='?')
    ap.add_argument('--other', action='store_true', help='build: the other end of the servo turn (4096 - position)')
    a = ap.parse_args()
    scs, ph, pk = open_bus(a.port)
    if a.cmd == 'scan':
        ids = ping_all(scs, ph, pk)
        names = {v: k for k, v in IDS.items()}
        print('answering:', ', '.join(f'{i} ({names.get(i, "?")})' for i in ids) or 'none (power on? cable?)')
    elif a.cmd == 'setid':
        new = int(a.arg); ids = ping_all(scs, ph, pk)
        if len(ids) != 1:
            sys.exit(f'need exactly ONE servo on the bus, found ids {ids}: unplug the others (new servos all come as id 1)')
        old = ids[0]
        w1(scs, ph, pk, old, ADDR_TORQUE, 0); w1(scs, ph, pk, old, ADDR_LOCK, 0)
        w1(scs, ph, pk, old, ADDR_ID, new); time.sleep(0.05)
        w1(scs, ph, pk, new, ADDR_LOCK, 1)
        print(f'id {old} -> {new}' if ping_all(scs, ph, pk) == [new] else 'id write did not take: try again')
    elif a.cmd == 'build':
        j = a.arg; sid = IDS[j]; p, toward = BUILD[j]
        if a.other: p = 4096 - p
        w1(scs, ph, pk, sid, ADDR_ACC, 20); w2(scs, ph, pk, sid, ADDR_SPEED, 400)       # slow and gentle
        w1(scs, ph, pk, sid, ADDR_TORQUE, 1); w2(scs, ph, pk, sid, ADDR_GOAL, p)
        time.sleep(2.0)
        print(f'{j} (id {sid}) holding {p} (now at {pos(scs, ph, pk, sid)}). Fit the gear / horn with the joint at its '
              'zero pose (arm hanging straight down, jaws closed). The servo stays powered until "off".')
    elif a.cmd == 'watch':
        j = a.arg; sid = IDS[j]; p, toward = BUILD[j]
        w1(scs, ph, pk, sid, ADDR_TORQUE, 0)
        print(f'{j}: torque off. Move the joint by hand over its whole range. Ctrl+C to stop.')
        if toward: print(f'CHECK: {toward} must make the number go DOWN, and it must never jump between ~0 and ~4095.')
        last = pos(scs, ph, pk, sid); lo = hi = last
        try:
            while True:
                v = pos(scs, ph, pk, sid)
                if abs(v - last) > 2000: print('\n!! the reading jumped across 0 / 4095: refit with the other end')
                lo, hi, last = min(lo, v), max(hi, v), v
                print(f'\r  position {v:5d}   seen {lo:5d} .. {hi:5d}   ', end='', flush=True); time.sleep(0.05)
        except KeyboardInterrupt:
            print()
    elif a.cmd == 'off':
        for i in ping_all(scs, ph, pk): w1(scs, ph, pk, i, ADDR_TORQUE, 0)
        print('torque off')
    ph.closePort()


if __name__ == '__main__':
    main()
