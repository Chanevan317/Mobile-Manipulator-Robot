"""Joint test for one or both assembled mini arms: each joint ON ITS OWN goes to one end of its test range, the other end and
back to 0 (2 s at each), the rest of the arm still. Reports per joint where it got to, the load and the temperature
(also reports/arm_joints_<arm>_<time>.csv). Wrist joints are tested with the arm forward (shoulder 60, elbow 60) so the
hand is free. Starts 3 s after you run it (--delay). Ctrl+C stops and holds the arm (torque on).

    python tools/arm_joint_test.py --arm right        # all joints (about 1.5 min); board found by its serial number
    python tools/arm_joint_test.py --arm left
    python tools/arm_joint_test.py --arm both         # both arms together, mirror images (each on its own board)
    python tools/arm_joint_test.py --arm both --dry   # read both arms, print the targets, no motion
    python tools/arm_joint_test.py --list                                 # print the steps
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import arm_common as A

# joint: (test ends (inside the joint range, a few degrees short of the stops), base pose while it moves)
FWD = {'up': 60, 'bend': 60}
TESTS = [
    ('grip',   (40,),      {}),          # these 3 have one end at 0: out to the far end and back
    ('up',     (135,),     {}),          # forward only: never back (table behind the robot)
    ('out',    (80,),      {}),
    ('bend',   (100,),     {'up': 60}),
    ('froll',  (90, -90),  FWD),
    ('wpitch', (60, -60),  FWD),
    ('wpan',   (70, -45),  FWD),
]
NAMES = dict(grip='gripper', up='shoulder pitch', out='shoulder roll', bend='elbow', froll='forearm roll',
             wpitch='wrist pitch', wpan='wrist pan')

STEPS = []
for j, ends, base in TESTS:
    for v in ends:
        STEPS.append((f'{NAMES[j]} {v:+g}', {**base, j: v}))
    STEPS.append((f'{NAMES[j]} back to 0', dict(base)))
STEPS.append(('hang (zero pose)', {}))

if __name__ == '__main__':
    A.run_steps(STEPS, A.args(__doc__), 'arm_joints')
