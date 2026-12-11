"""Give the FOLLOWER arm's servos their ids 1..6 and the bus speed (run in lerobot_env). Same ids as the leader.

    conda activate lerobot_env
    python train_pipeline/follower/setup_ids.py --port /dev/serial/by-id/usb-1a86_..._-if00

Connect ONE servo at a time to the Waveshare board when asked (the others unplugged), gripper first. New STS3215s all
come as id 1, so two connected at once would both answer.
    ... --only wrist_pitch      one replaced servo only
"""
import argparse, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import follower_arm as FA                                                 # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--port', default=os.environ.get('FOLLOWER_PORT'))
ap.add_argument('--only', default='', help='comma-separated joints (shoulder, elbow, wrist_pan, wrist_pitch, wrist_roll, gripper)')
args = ap.parse_args()
if not args.port:
    ap.error('give --port (ls -l /dev/serial/by-id/) or set FOLLOWER_PORT')

from lerobot.motors import Motor, MotorNormMode                           # noqa: E402
from lerobot.motors.feetech import FeetechMotorsBus                       # noqa: E402

WHERE = {'shoulder': 'the shoulder servo (in the arm base, part 01/02)', 'elbow': 'the elbow servo (end of the upper arm)',
         'wrist_pan': 'the wrist-pan servo (end of the forearm)', 'wrist_pitch': 'the pitch servo (in the wrist housing)',
         'wrist_roll': 'the roll servo (on the tilt fork)', 'gripper': 'the gripper servo (in the roll yoke, drives the pinion)'}
bus = FeetechMotorsBus(port=args.port, motors={j: Motor(sid, 'sts3215', MotorNormMode.DEGREES) for j, sid, _, _ in FA.JOINTS})
only = [j for j in args.only.split(',') if j]
bad = [j for j in only if j not in WHERE]
if bad:
    ap.error(f'unknown joint(s) {bad}: use {list(WHERE)}')
for j, sid, _, _ in reversed(FA.JOINTS):
    if only and j not in only:
        continue
    input(f'Connect the board to {WHERE[j]} ONLY (id {sid}), then press Enter.')
    bus.setup_motor(j)
    print(f"  {j}: id {sid}, {bus.default_baudrate} baud")
print('done. Next: python train_pipeline/follower/calibrate.py --port ...')
