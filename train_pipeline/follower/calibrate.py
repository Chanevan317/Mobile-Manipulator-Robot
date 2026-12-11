"""Calibrate the FOLLOWER arm: zero pose, directions, gripper travel; writes each servo's homing offset + position limits.

    conda activate lerobot_env        (or env_isaaclab: needs only feetech-servo-sdk)
    python train_pipeline/follower/calibrate.py --port /dev/serial/by-id/usb-1a86_..._-if00     # or FOLLOWER_PORT=...
    ... --name follower_mono      calibration file (default)

Torque stays OFF the whole time: you move the arm by hand. Support the wrist and gripper while you do.
What it writes INTO THE SERVOS (EEPROM), at the end, after you confirm:
  - Homing_Offset: the zero pose reads 2048 (gripper: the middle of its travel), so no travel crosses the encoder seam
  - Min / Max_Position_Limit: the URDF limits + 3 deg (the gripper: 3 deg past closed .. 10 deg short of fully open): the servo itself
    refuses goals further than that
and train_pipeline/follower/calibration/<name>.json (commit it: it belongs to this arm).
Do NOT run lerobot-calibrate on this arm afterwards: it rewrites the homing offsets (follower_arm notices).
"""
import argparse, json, math, os, select, sys, time
from datetime import date
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import follower_arm as FA                                                 # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--port', default=os.environ.get('FOLLOWER_PORT'))
ap.add_argument('--name', default=FA.DEFAULT_NAME)
args = ap.parse_args()
if not args.port:
    ap.error('give --port (ls -l /dev/serial/by-id/) or set FOLLOWER_PORT')

ZERO_POSE = """ZERO POSE (the URDF's zero; hold it with your hands, torque is off)
  - upper arm straight out from the arm base, along the base's centre line (the MIDDLE of the shoulder's travel)
  - forearm and wrist in one straight line with the upper arm
  - gripper level (pointing straight out, not tipped up or down)
  - roll 0: the two jaws side by side, left and right (not one above the other)
  - jaws CLOSED (touching)"""
POSITIVE = {
    'shoulder': 'turn the WHOLE ARM to the LEFT (counter-clockwise seen from above), about 45 deg',
    'elbow': 'bend the forearm to the LEFT at the elbow (counter-clockwise seen from above), about 45 deg',
    'wrist_pan': 'turn the wrist to the LEFT (counter-clockwise seen from above), about 45 deg',
    'wrist_pitch': 'tip the gripper DOWN, about 45 deg',
    'wrist_roll': 'turn the gripper CLOCKWISE as you see it from BEHIND (looking along the arm), about 45 deg',
    'gripper': 'open the jaws FULLY (turn the pinion by hand / pull the jaws apart until they stop) and hold them',
}
MIN_MOVE, OTHER_MOVE, HZ = 15.0, 10.0, 20
TPD = FA.ticks_per_deg()


def live(render):
    shown = 0
    while True:
        lines = render()
        if shown:
            sys.stdout.write(f'\033[{shown}F')
        sys.stdout.write(''.join('\033[2K' + ln + '\n' for ln in lines)); sys.stdout.flush()
        shown = len(lines)
        if select.select([sys.stdin], [], [], 1.0 / HZ)[0]:
            if sys.stdin.readline() == '':
                raise SystemExit('\ninput closed: stopped, nothing written')
            return


def wrap(t):
    return (t + FA.TICKS / 2) % FA.TICKS - FA.TICKS / 2


bus = FA.Bus(args.port)
bus.torque(False)
print(f'connected: 6 servos on {args.port}. Torque OFF: hold the arm.')
old = {i: bus.read(i, 'homing', 11) for i in bus.ids}
print(f'  clearing the old homing offsets {old} and position limits (so the readings are raw) ...')
for i in bus.ids:
    bus.write_eeprom(i, 'homing', 0, 11); bus.write_eeprom(i, 'min_lim', 0); bus.write_eeprom(i, 'max_lim', FA.TICKS - 1)

try:
    print('\n1/4  ' + ZERO_POSE + '\n')
    hist = []

    def r_zero():
        p = bus.read_pos(); hist.append(p); del hist[:-HZ // 2]
        rows = []
        for j, sid, _, _ in FA.JOINTS:
            sp = max(abs(wrap(h[sid] - hist[0][sid])) for h in hist)
            rows.append(f'  {j:12s} id {sid}  raw {p[sid]:5d}  {"still" if sp <= 8 else "MOVING"}')
        return rows + ['', '  Hold the zero pose still (every joint "still"), then press Enter.']
    live(r_zero)
    zero = bus.read_avg(30)

    print('\n2/4  Directions: from the zero pose, move ONLY the joint asked, press Enter, then bring it back.\n')
    sign, open_ticks = {}, None
    for j, sid, _, _ in FA.JOINTS:
        while True:
            acc = {s: 0.0 for s in bus.ids}; last = dict(zero)           # unwrapped travel (the gripper turns ~215 deg)

            def r_dir():
                p = bus.read_pos(); rows = []
                for jj, s, _, _ in FA.JOINTS:
                    acc[s] += wrap(p[s] - last[s]); last[s] = p[s]
                    d = acc[s] / TPD
                    note = (('ok: press Enter' if abs(d) >= MIN_MOVE else f'move it (at least {MIN_MOVE:.0f} deg)') if jj == j
                            else ('keep this one still!' if abs(d) > OTHER_MOVE else ''))
                    rows.append(f'{">" if jj == j else " "} {jj:12s} id {s}  {d:+7.1f} deg  {note}')
                return rows + ['', f'  {j}: {POSITIVE[j]}, then Enter.']
            live(r_dir)
            d = acc[sid] / TPD
            if abs(d) >= MIN_MOVE:
                break
            print(f'    it moved only {d:+.1f} deg: further please\n')
        sign[j] = 1 if d > 0 else -1
        if j == 'gripper':
            open_ticks = abs(acc[sid])
            print(f'    gripper: sign {sign[j]:+d}, fully open = {abs(d):.0f} deg of servo '
                  f'(expected ~{FA.OPEN_DEG_EXPECTED:.0f} for 45 mm per jaw)')
            if not 0.7 * FA.OPEN_DEG_EXPECTED < abs(d) < 1.3 * FA.OPEN_DEG_EXPECTED:
                print('    !! far from the expected travel: were the jaws really closed at the start and fully open now?')
        else:
            print(f'    {j}: sign {sign[j]:+d} ({d:+.1f} deg). Bring it back to zero.\n')

    cal = {'name': args.name, 'date': str(date.today()), 'port': args.port, 'homing_offsets': {}, 'joints': {}}
    for j, sid, _, lim in FA.JOINTS:
        if lim is None:
            off = FA.homing_for(zero[sid] + sign[j] * open_ticks / 2)
            cal['joints'][j] = {'id': sid, 'sign': sign[j], 'closed': round(wrap(zero[sid] - off) % FA.TICKS, 1),
                                'open_ticks': round(open_ticks, 1)}
        else:
            off = FA.homing_for(zero[sid])
            cal['joints'][j] = {'id': sid, 'sign': sign[j], 'zero': round(wrap(zero[sid] - off) % FA.TICKS, 1)}
        cal['homing_offsets'][sid] = off
    lims = {sid: FA.limits_ticks(cal, j, lim) for j, sid, _, lim in FA.JOINTS}
    print('\n3/4  To write into the servos:')
    for j, sid, _, lim in FA.JOINTS:
        print(f'  {j:12s} id {sid}: homing {cal["homing_offsets"][sid]:+5d}, limits {lims[sid][0]}..{lims[sid][1]}')
    if input('Write these into the servos (EEPROM)? [y/N] ').strip().lower() != 'y':
        sys.exit('nothing written (old offsets were cleared: run calibrate.py again before teleop)')
    for j, sid, _, _ in FA.JOINTS:
        bus.write_eeprom(sid, 'homing', cal['homing_offsets'][sid], 11)
        bus.write_eeprom(sid, 'min_lim', lims[sid][0]); bus.write_eeprom(sid, 'max_lim', lims[sid][1])
    back = {i: bus.read(i, 'homing', 11) for i in bus.ids}
    if back != cal['homing_offsets']:
        sys.exit(f'!! read back {back}, wrote {cal["homing_offsets"]}: not saved, run again')

    print('\n4/4  Check (torque still off): the zero pose must read ~0, each joint must turn the way the arrows say.\n')
    F = FA.Follower(bus=bus, calib=cal)

    def r_check():
        s = F.state(); rows = []
        for j, sid, name, lim in FA.JOINTS:
            if lim is None:
                rows.append(f'  {j:12s} {s[name] * 1000:6.1f} mm   (0 closed .. 90 open)')
            else:
                d = math.degrees(s[name])
                rows.append(f'  {j:12s} {d:+7.1f} deg  limits {lim[0]:+.0f}..{lim[1]:+.0f}{"  OUTSIDE" if not lim[0] <= d <= lim[1] else ""}')
        return rows + ['', '  Move each joint a little both ways; press Enter when all looks right.']
    live(r_check)
finally:
    bus.close()

if input(f'Save {FA.calib_path(args.name)}? [y/N] ').strip().lower() == 'y':
    FA.CALIB_DIR.mkdir(exist_ok=True)
    FA.calib_path(args.name).write_text(json.dumps(cal, indent=1) + '\n')
    print('saved. Next: python train_pipeline/follower/teleop_real.py --dry_run')
else:
    print('not saved (the servos keep the new offsets / limits; run again to save)')
