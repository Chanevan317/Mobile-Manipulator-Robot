"""Calibrate one mini arm (torque OFF, you move the arm by hand, Enter at each step):
  1. zero pose (hanging straight down, jaws closed) -> zero reading of every servo
  2. shoulder forward, shoulder out, elbow forward, gripper open (~30 deg each, one at a time) -> direction of each
  3. wrist pan to each end stop -> its direction (+ = the big side, as the model: -55 .. 90)
Then it writes each servo's offset (register 31, EEPROM) so the zero pose reads a value that keeps the joint's whole
range inside 0..4095 (never across the seam), checks the readings, and saves calibration/<arm>_arm.json (same format
as the right arm's). Forearm roll / wrist pitch: + = reading up (as arm_common says), not asked.

    python tools/arm_calibrate.py --arm left           # board found by its serial number (arm_common.PORTS)
    python tools/arm_calibrate.py --arm left --port /dev/ttyACM0
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import argparse, json, os, sys, time
import arm_common as A

A_OFFSET, A_LOCK = 31, 55
MARGIN = 60                     # ticks kept clear of 0 / 4095 at the ends of each range


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--arm', choices=['left', 'right'], required=True)
    ap.add_argument('--port')
    a = ap.parse_args()
    port = a.port or A.PORTS[a.arm]
    out = os.path.join(A.HERE, 'calibration', f'{a.arm}_arm.json')
    arm = A.Arm(a.arm, port)

    def raw(j):                                           # position with the current offset taken out
        sid = A.JOINTS[j][0]
        o = arm.r2(sid, A_OFFSET); off = -(o & 2047) if o & 2048 else o
        return (arm.r2(sid, A.A_POS) + off) % 4096

    def wrap(d):
        return (d + 2048) % 4096 - 2048

    for j in A.ORDER:
        if arm.pk.ping(arm.ph, A.JOINTS[j][0])[1] != arm.scs.COMM_SUCCESS:
            sys.exit(f'{j} (id {A.JOINTS[j][0]}) does not answer')
        arm.w1(A.JOINTS[j][0], A.A_TORQUE, 0)
    print(f'{a.arm} arm on {port}: 7 servos answer, torque OFF (move it by hand)\n')

    input('1. Put the arm in the ZERO POSE (hanging straight down, jaws closed), hold it still, press Enter ')
    zero = {j: raw(j) for j in A.ORDER}
    print('   zero readings: ' + '  '.join(f'{j} {zero[j]}' for j in A.ORDER) + '\n')

    sign = {'froll': 1, 'wpitch': 1}
    for k, (j, what) in enumerate([('up', 'SHOULDER FORWARD / up'), ('out', 'SHOULDER OUT to the side'),
                                   ('bend', 'ELBOW: forearm forward / up'), ('grip', 'GRIPPER OPEN')], start=2):
        while True:
            input(f'{k}. Zero pose, then move ONLY the {what} about 30 deg, hold it, press Enter ')
            d = wrap(raw(j) - zero[j])
            deg = abs(d) / A.TPD / A.JOINTS[j][2]
            if deg < 8:
                print(f'   only {deg:.0f} deg seen on {j}: move it further and try again'); continue
            sign[j] = 1 if d > 0 else -1
            print(f'   {j}: {deg:.0f} deg, reading went {"UP" if d > 0 else "DOWN"} -> sign {sign[j]:+d}\n')
            break

    while True:
        input('6. Turn the WRIST PAN gently to one END STOP, hold, press Enter ')
        e1 = wrap(raw('wpan') - zero['wpan'])
        input('   now to the OTHER end stop, hold, press Enter ')
        e2 = wrap(raw('wpan') - zero['wpan'])
        if e1 * e2 >= 0 or min(abs(e1), abs(e2)) / A.TPD < 20:
            print(f'   ends at {e1 / A.TPD:+.0f} / {e2 / A.TPD:+.0f} deg from zero: not one on each side, try again'); continue
        big = e1 if abs(e1) > abs(e2) else e2
        sign['wpan'] = 1 if big > 0 else -1
        print(f'   wrist pan stops at {e1 / A.TPD:+.0f} / {e2 / A.TPD:+.0f} deg (servo), big side reading '
              f'{"UP" if big > 0 else "DOWN"} -> sign {sign["wpan"]:+d}\n')
        break

    # zero reading per joint: the joint range centred in 0..4095 (geared joints: 2 servo deg per joint deg)
    cal = {}
    for j in A.ORDER:
        sid, _, k, (lo, hi) = A.JOINTS[j]
        s = sign[j]
        zt = round(2048 - s * (lo + hi) / 2 * k * A.TPD)
        ends = sorted(zt + s * v * k * A.TPD for v in (lo, hi))
        assert ends[0] >= MARGIN and ends[1] <= 4095 - MARGIN, f'{j}: range does not fit in one turn'
        off = wrap(zero[j] - zt)                         # reading = raw - offset
        cal[j] = dict(id=sid, raw_zero=zero[j], offset=off, zero_ticks=zt, sign=s)
    print('offsets to write: ' + '  '.join(f'{j} {cal[j]["offset"]:+d}' for j in A.ORDER))
    if input('Write them into the servos (EEPROM) and save the file? [y/N] ').strip().lower() != 'y':
        sys.exit('not written, nothing saved')
    input('Put the arm back in the ZERO POSE, hold it, press Enter ')
    for j in A.ORDER:
        sid, off = cal[j]['id'], cal[j]['offset']
        arm.w1(sid, A_LOCK, 0)
        v = (abs(off) & 2047) | (2048 if off < 0 else 0)
        for _ in range(3):
            if arm.pk.write2ByteTxRx(arm.ph, sid, A_OFFSET, v)[0] == arm.scs.COMM_SUCCESS: break
        else:
            sys.exit(f'{j}: offset write failed')
        arm.w1(sid, A_LOCK, 1)
    time.sleep(0.2)
    print('\ncheck (zero pose):')
    bad = []
    for j in A.ORDER:
        r = arm.r2(cal[j]['id'], A.A_POS)
        deg = A.degrees(j, r, (cal[j]['zero_ticks'], cal[j]['sign']))
        print(f'  {j:6s} reads {r:4d} (zero {cal[j]["zero_ticks"]:4d}) -> {deg:+6.1f} deg')
        if abs(deg) > 10: bad.append(j)
    doc = dict(arm=a.arm, recorded=time.strftime('%Y-%m-%d %H:%M:%S'), port=port,
               method='tools/arm_calibrate.py: zero pose by hand, directions by hand moves, wrist pan from its end stops; '
                      'offsets written to register 31 (reading = raw - offset); zero_ticks centre each range in 0..4095',
               joints=cal)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    json.dump(doc, open(out, 'w'), indent=1)
    print(f'\nsaved {out}' + (f'\nWARNING: {", ".join(bad)} read more than 10 deg off zero: was the arm in the zero pose?' if bad else ''))
    print(f'next: python tools/arm_joint_test.py --arm {a.arm} --dry')


if __name__ == '__main__':
    main()
