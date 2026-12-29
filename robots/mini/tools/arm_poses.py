"""Pose series for one or both assembled mini arms: moves through a list of whole-arm poses, holds each 2 s, and reports per
joint where it really got to, the load and the temperature (also reports/arm_poses_<arm>_<time>.csv).
Starts 3 s after you run it (--delay). Ctrl+C stops and holds the arm (torque on).

    python tools/arm_poses.py --arm right             # all poses (about 1.5 min); board found by its serial number
    python tools/arm_poses.py --arm both              # both arms together, mirror images (each on its own board)
    python tools/arm_poses.py --arm both --only 3 4   # just poses 3 and 4 (then back to hang)
    python tools/arm_poses.py --list                  # print the poses, no arm needed
    python tools/arm_poses.py --arm both --dry        # read the arms, show the targets, don't move
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import arm_common as A

# (name, {joint: degrees}); joints not named are 0. Each pose is held HOLD seconds.
POSES = [
    ('hang (zero pose)', {}),
    ('gripper open', {'grip': 40}),
    ('gripper closed', {'grip': 0}),
    ('shoulder up 45', {'up': 45}),
    ('shoulder up 90 (arm straight forward)', {'up': 90}),
    ('shoulder up 135', {'up': 135}),
    ('shoulder back 20', {'up': -20}),
    ('elbow 60, shoulder 45', {'up': 45, 'bend': 60}),
    ('elbow 100, shoulder 90', {'up': 90, 'bend': 100}),
    ('roll out 30', {'out': 30}),
    ('roll out 80', {'out': 80}),
    ('roll out 30, shoulder 60, elbow 60', {'out': 30, 'up': 60, 'bend': 60}),
    ('forearm roll +90 (arm forward, elbow 60)', {'up': 60, 'bend': 60, 'froll': 90}),
    ('forearm roll -90', {'up': 60, 'bend': 60, 'froll': -90}),
    ('wrist pitch +60', {'up': 60, 'bend': 60, 'wpitch': 60}),
    ('wrist pitch -60', {'up': 60, 'bend': 60, 'wpitch': -60}),
    ('wrist pan +70 (the big side)', {'up': 60, 'bend': 60, 'wpan': 70}),
    ('wrist pan -45', {'up': 60, 'bend': 60, 'wpan': -45}),
    ('mixed reach, gripper half open', {'up': 70, 'out': 20, 'bend': 80, 'froll': 30, 'wpitch': 30, 'wpan': 20, 'grip': 25}),
    ('hang (zero pose)', {}),
]


if __name__ == '__main__':
    A.run_steps(POSES, A.args(__doc__), 'arm_poses')
