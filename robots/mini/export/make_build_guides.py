"""Step pictures for the build guides in docs/mini_build/ (guide_render.py): python export/make_build_guides.py [name ...]
Orange = the parts of that step. Every arm step (a*) and shoulder-block step (t1..t5) is drawn twice: left, and the right
side as <name>_right.png (2026-12-23, user: building the right arm from left-arm pictures was confusing). The page
03_arm_right.md is WRITTEN from 03_arm_left.md (edit only the left page, then run this script, or `--pages` alone)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, HERE)
from guide_render import Scene

OUT = os.path.join(HERE, '..', '..', 'docs', 'mini_build', 'img')
BLOCK = ['torso:shoulder_block_0']
SH = BLOCK + ['torso:bearing_6808_0_*', 'torso:shoulder_servo_0', 'torso:gear20_0',
              'left_shoulder:gear40_shoulder', 'left_shoulder:gear_washer_shoulder', 'left_shoulder:shoulder_hub',
              'left_shoulder:hub_ring_shoulder']
SH_R = [s.replace('_0', '_1') for s in SH[:4]] + [s.replace('left_', 'right_') for s in SH[4:]]
SHELL = ['torso:shell'] + SH + SH_R
CAR = ['column:*', 'carriage:*']
TORSO = SHELL + ['torso:m5_*', 'torso:chain_bracket', 'torso:board_plate_*', 'torso:servo_board_*', 'torso:usb_hub']
ROLL = ['left_shoulder:shoulder_frame', 'left_shoulder:bearing_6808_roll*']
ROLL2 = ROLL + ['left_shoulder:roll_servo', 'left_shoulder:pinion_roll']
UA = ['left_upper_arm:upper_arm', 'left_upper_arm:roll_sector', 'left_upper_arm:elbow_servo', 'left_upper_arm:pinion_elbow',
      'left_upper_arm:bearing_6808_*']
UA2 = UA + ['left_upper_arm:roll_pin_*']
FA = ['left_forearm:gear40_elbow', 'left_forearm:gear_washer_elbow', 'left_forearm:forearm', 'left_forearm:elbow_washer',
      'left_forearm:forearm_cheek']
WB = ['left_forearm_lower:*']
WF = ['left_wrist:wrist_fork', 'left_wrist:wrist_pan_servo']
HAND = ['left_hand:hand', 'left_hand:gripper_servo']
LINKAGE = ['left_crank_*:*', 'left_rocker_*:*', 'left_finger_a:finger_a', 'left_finger_b:finger_b']
COVER = ['left_hand:front_cover', 'left_finger_*:finray_*']
CAM = ['left_hand:camera_cradle', 'left_hand:camera_board']
ARM = ROLL2 + UA2 + FA + ['left_forearm:forearm_roll_servo'] + WB + WF + HAND + LINKAGE + COVER + CAM
HEAD = ['torso:pan_servo', 'neck:*', 'head:*']
NOCAB = lambda L: [s for s in L if 'cables' not in s]
FRONT_L = (40, 18)            # from the front-left
STEPS = {   # name: (scene, done, new, view, fit, margin, ghost, q)
    # torso + shoulder blocks
    't1_block': ('mini', [], BLOCK, (40, 20), 'new', 0.15, [], None),
    't2_bearings': ('mini', BLOCK, ['torso:bearing_6808_0_*'], (60, 15), 'new', 0.6, [], None),
    't3_servo': ('mini', BLOCK + ['torso:bearing_6808_0_*'], ['torso:shoulder_servo_0', 'torso:gear20_0'], (40, 20), 'new', 0.8, [], None),
    't4_hub': ('mini', SH[:4], ['left_shoulder:gear40_shoulder', 'left_shoulder:gear_washer_shoulder', 'left_shoulder:shoulder_hub'], (60, 15), 'new', 0.5, [], None),
    't5_ring': ('mini', SH[:-1], ['left_shoulder:hub_ring_shoulder'], (-50, 15), 'new', 0.9, [], None),
    't6_shell': ('mini', SH + SH_R, ['torso:shell'], (35, 22), 'all', 0.08, [], None),
    't7_carriage': ('mini', SHELL, ['torso:m5_*'], (-140, 20), 'all', 0.10, CAR, None),
    't8_boards': ('mini', SHELL + ['torso:m5_*'], ['torso:chain_bracket', 'torso:board_plate_left', 'torso:board_plate_right', 'torso:servo_board_left', 'torso:servo_board_right', 'torso:usb_hub'], (25, 35), 'all', 0.08, [], None),
    't9_head_board': ('mini', SHELL + ['torso:m5_*', 'torso:usb_hub'], ['torso:board_plate_head', 'torso:servo_board_head'], (20, 12), 'all', 0.08, [], None),
    # arm
    'a1_roll_frame': ('mini', TORSO, ROLL, FRONT_L, 'new', 0.7, [], None),
    'a2_roll_servo': ('mini', TORSO + ROLL, ['left_shoulder:roll_servo', 'left_shoulder:pinion_roll'], FRONT_L, 'new', 1.2, [], None),
    'a3_upper_arm': ('mini', TORSO + ROLL2, UA, FRONT_L, 'new', 0.35, [], None),
    'a4_roll_pins': ('mini', TORSO + ROLL2 + UA, ['left_upper_arm:roll_pin_*'], (80, 10), 'new', 2.0, [], None),
    'a4_pin_back': ('mini', TORSO + ROLL2 + UA, ['left_upper_arm:roll_pin_a'], (160, 15), 'new', 2.2, [], None),
    'a4_pin_front': ('mini', TORSO + ROLL2 + UA, ['left_upper_arm:roll_pin_b'], (20, 15), 'new', 2.2, [], None),
    'a5_elbow': ('mini', TORSO + ROLL2 + UA2, FA, (70, 10), 'new', 0.35, [], None),
    'a6_forearm_roll': ('mini', ROLL2 + UA2 + FA, ['left_forearm:forearm_roll_servo'], FRONT_L, 'new', 1.5, [], None),
    'a7_wrist_block': ('mini', ROLL2 + UA2 + FA + ['left_forearm:forearm_roll_servo'], WB, FRONT_L, 'new', 1.2, [], None),
    'a8_wrist_fork': ('mini', UA2 + FA + ['left_forearm:forearm_roll_servo'] + WB, WF, FRONT_L, 'new', 0.6, [], None),
    'a9_hand': ('mini', FA + ['left_forearm:forearm_roll_servo'] + WB + WF, HAND, FRONT_L, 'new', 0.5, [], None),
    'a10_linkage': ('mini', WB + WF + HAND, LINKAGE, (15, 10), 'new', 0.5, [], None),
    'a11_cover': ('mini', WB + WF + HAND + LINKAGE, COVER, FRONT_L, 'new', 0.4, [], None),
    'a12_camera': ('mini', WF + HAND + LINKAGE + COVER, CAM, (-30, 25), 'new', 1.2, [], None),
    'a13_cables': ('mini', TORSO + ARM, ['*:cables*'], (55, 12), 'all', 0.06, [], None),
    # head
    'h1_pan': ('mini', TORSO, ['torso:pan_servo'], (15, -20), 'all', 0.08, [], None),
    'h2_neck': ('mini', TORSO + ['torso:pan_servo'], ['neck:*'], (35, 20), 'new', 1.2, [], None),
    'h3_camera': ('mini', TORSO + ['torso:pan_servo', 'neck:*'], ['head:*'], (35, 20), 'new', 0.9, [], None),
    'robot_done': ('mini', TORSO + ARM + [s.replace('left_', 'right_') for s in ARM] + HEAD, [], (35, 18), 'all', 0.05, CAR, None),
    # leader
    'l1_station': ('leader', [], ['leader_torso:foot*', 'leader_torso:post*', 'leader_torso:yoke*', 'leader_torso:case_[0-9]*'], (40, 15), 'new', 0.06, ['leader_torso:desk*'], None),
    'l2_encoder': ('leader', ['leader_left_upper_arm:upper_arm*'], ['leader_left_upper_arm:enc_*', 'leader_left_upper_arm:cap_*'], (-50, 20), 'new', 2.0, [], None),
    'l3_knuckles': ('leader', ['leader_torso:foot*', 'leader_torso:post*', 'leader_torso:yoke*', 'leader_torso:cap*'],
                    ['leader_left_shoulder:*', 'leader_left_upper_arm:*', 'leader_left_forearm:*', 'leader_left_forearm_lower:*', 'leader_left_wrist:*'], (40, 15), 'new', 0.15, [], None),
    'l4_gripper': ('leader', ['leader_left_wrist:*'], ['leader_left_hand:*', 'leader_left_crank_*:*', 'leader_left_rocker_*:*'], (30, 15), 'new', 0.5, [], None),
    'l5_handle': ('leader', ['leader_left_wrist:*', 'leader_left_hand:*', 'leader_left_crank_*:*', 'leader_left_rocker_*:*'], ['leader_left_finger_*:*'], (30, -35), 'new', 0.2, [], None),
    'l6_case': ('leader', ['leader_torso:yoke*', 'leader_torso:case_[0-9]*', 'leader_torso:cap*'], ['leader_torso:pico*', 'leader_torso:tca*', 'leader_torso:ams*', 'leader_torso:power*', 'leader_torso:case_cables*', 'leader_torso:usb_plug*', 'leader_torso:case_clip_[0-9]_*'], (20, 8), 'new', 0.25, [], None),
    'l7_done': ('leader', ['leader_torso:*', 'leader_left_*:*', 'leader_right_*:*'], [], (40, 15), 'all', 0.05, [], None),
}

# exploded views (2026-12-24, user: "why aren't the washers in the guides"): the 1 mm gear washers sit hidden inside the
# block, so each gear stack is also drawn pulled apart along its axis (y), parts labelled in order.
# name: (parts, view, {spec: y offset m}, {spec: label})
EXPLODED = {
    't4_stack': (['torso:bearing_6808_0_*', 'torso:gear20_0'] + SH[4:], (25, 18),
                 {'torso:bearing_6808_0_5*': -0.030, 'left_shoulder:hub_ring_shoulder': -0.060, 'left_shoulder:gear_washer_shoulder': -0.014,
                  'torso:bearing_6808_0_7*': 0.016, 'left_shoulder:shoulder_hub': 0.050, 'torso:gear20_0': 0.0},
                 {'left_shoulder:hub_ring_shoulder': '05 hub ring\n(inside)', 'torso:bearing_6808_0_5*': 'inner\n6808',
                  'left_shoulder:gear_washer_shoulder': '03 washer 1 mm', 'left_shoulder:gear40_shoulder': '02 gear 40 T',
                  'torso:bearing_6808_0_7*': 'outer\n6808', 'left_shoulder:shoulder_hub': '04 hub\n(from outside)',
                  'torso:gear20_0': '01 pinion'}),
    'a5_stack': (['left_upper_arm:bearing_6808_*'] + FA, (25, 18),
                 {'left_forearm:forearm': -0.065, 'left_upper_arm:bearing_6808_-*': -0.030, 'left_forearm:gear_washer_elbow': -0.014,
                  'left_upper_arm:bearing_6808_7': 0.016, 'left_forearm:elbow_washer': 0.032, 'left_forearm:forearm_cheek': 0.052},
                 {'left_forearm:forearm': '15 forearm hub\n(from inside)', 'left_upper_arm:bearing_6808_-*': 'inner\n6808',
                  'left_forearm:gear_washer_elbow': '14 washer 1 mm', 'left_forearm:gear40_elbow': '13 gear 40 T',
                  'left_upper_arm:bearing_6808_7': 'outer\n6808', 'left_forearm:elbow_washer': '16 washer 2 mm',
                  'left_forearm:forearm_cheek': '17 cheek\n(outside)'}),
    # fingers on the crank / link tips (2026-12-24, user: "how do i screw the gripper servo sticks and the gripper"): fingers
    # pulled 25 mm down off the tips
    # pivots (2026-12-24, user: "the rockers a and b, as well as the rockers attached to the servo"): crank_a, the rockers and
    # the cover pulled forward (+x) off the palm, in the order they go on
    'a10_pivots': ((['left_hand:hand', 'left_hand:gripper_servo', 'left_crank_b:*'], ['left_crank_a:*', 'left_rocker_*:*', 'left_hand:front_cover']), (62, 8),
                   {'left_crank_a:*': (0.016, 0, 0), 'left_rocker_*:*': (0.034, 0, 0), 'left_hand:front_cover': (0.075, 0, 0)},
                   {'left_crank_a:*': '24 crank (dark: 23 on the horn)',
                    'left_rocker_a:*': '25/26\nrockers', 'left_hand:front_cover': '27 cover'}),
    'a10_fingers': ((['left_crank_*:*', 'left_rocker_*:*', 'left_hand:gripper_servo'], ['left_finger_a:finger_a', 'left_finger_b:finger_b']), (30, 28),
                    {'left_finger_a:finger_a': (0, 0, -0.028), 'left_finger_b:finger_b': (0, 0, -0.028)},
                    {'left_crank_b:*': '23 crank on the servo', 'left_rocker_b:*': '25/26 link', 'left_finger_a:finger_a': '21/22 finger', 'left_finger_b:finger_b': '21/22 finger'}),
    # Fin Ray tips (2026-12-24, user: "how do i screw the fingers on those sticks?"): each tip pulled 30 mm down off its tongue
    'a11_finray': (['left_finger_a:*', 'left_finger_b:*'], (25, 12),
                   {'left_finger_*:finray_*': (0, 0, -0.030)},
                   {'left_finger_a:finger_a': '21/22 finger: tongue,\n2 inserts in its front face', 'left_finger_b:finray_b': '28/29 Fin Ray tip (TPU)\nslides UP onto the tongue',
                    'left_finger_a:finray_a': '2 x M3 x 6 from the front\n(holes in the tip\'s front face)'}),
}


def _right(L):
    """the same part list on the robot's right side (torso shoulder block parts _0 -> _1, arm links left_ -> right_)"""
    out = []
    for x in L:
        lk, nm = x.split(':', 1)
        if lk == 'torso' and nm.startswith(('shoulder_block_0', 'bearing_6808_0_', 'shoulder_servo_0', 'gear20_0')):
            nm = nm.replace('_0', '_1', 1)
        out.append(lk.replace('left_', 'right_', 1) + ':' + nm)
    return out


for _n in [n for n in STEPS if n.startswith('a') or n in ('t1_block', 't2_bearings', 't3_servo', 't4_hub', 't5_ring')]:
    sc, done, new, view, fit, m, ghost, q = STEPS[_n]
    STEPS[_n + '_right'] = (sc, _right(done), _right(new), (-view[0], view[1]), fit, m, ghost, q)

for _n in list(EXPLODED):
    parts, view, ex, lab = EXPLODED[_n]
    EXPLODED[_n + '_right'] = ((_right(parts[0]), _right(parts[1])) if isinstance(parts, tuple) else _right(parts), (-view[0], view[1]), {_right([k])[0]: (-v if isinstance(v, float) else (v[0], -v[1], v[2])) for k, v in ex.items()},
                               {_right([k])[0]: v for k, v in lab.items()})

DOCS = os.path.join(HERE, '..', '..', 'docs', 'mini_build')
SIDE_L = 'This page is for the **left** arm (the robot\'s own left: stand behind the robot, facing where it faces). Use the parts\nin `CAD/mini/arm/print_ready_stl/left_arm/`. Building the right arm? Go to [3b. Right arm](03_arm_right.md).'
SIDE_R = 'This page is for the **right** arm (the robot\'s own right: stand behind the robot, facing where it faces). Use the parts\nin `CAD/mini/arm/print_ready_stl/right_arm/`: they are mirror images of the left ones. Building the left arm? Go to\n[3a. Left arm](03_arm_left.md).'


def write_right_page():
    """03_arm_right.md from 03_arm_left.md: right-side pictures, title, side note"""
    import re
    s = open(os.path.join(DOCS, '03_arm_left.md')).read()
    assert SIDE_L in s, 'side note missing in 03_arm_left.md'
    s = s.replace('# 3a. Left arm', '# 3b. Right arm', 1).replace(SIDE_L, SIDE_R, 1)
    s = re.sub(r'img/(a\d+_\w+?)\.png', r'img/\1_right.png', s)
    s = '<!-- written by robots/mini/export/make_build_guides.py from 03_arm_left.md: edit that page, not this one -->\n' + s
    open(os.path.join(DOCS, '03_arm_right.md'), 'w').write(s)
    print(os.path.join(DOCS, '03_arm_right.md'))


if __name__ == '__main__':
    if sys.argv[1:] == ['--pages']:
        write_right_page(); sys.exit()
    scenes = {'mini': Scene('mini.urdf'), 'leader': Scene('leader.urdf')}
    want = sys.argv[1:] or list(STEPS) + list(EXPLODED)
    for n in want:
        if n in EXPLODED:
            parts, view, ex, lab = EXPLODED[n]
            done_, new_ = parts if isinstance(parts, tuple) else ([], parts)
            print(scenes['mini'].shot(os.path.join(OUT, n + '.png'), done=done_, new=new_, view=view, fit='all', margin=0.16,
                                      explode={k: ((0, v, 0) if isinstance(v, float) else v) for k, v in ex.items()}, labels=lab, size=(1000, 750), ghost=[]))
            continue
        sc, done, new, view, fit, m, ghost, q = STEPS[n]
        p = scenes[sc].shot(os.path.join(OUT, n + '.png'), done=NOCAB(done) if n != 'a13_cables' else done, new=new,
                            view=view, fit=fit, margin=m, ghost=ghost, q=q, size=(1000, 750))
        print(p)
    if not sys.argv[1:]:
        write_right_page()
