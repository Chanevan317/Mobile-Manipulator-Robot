"""Closed-form inverse kinematics for one SCARA arm plus the lift, in the base_link frame.

The arm: shoulder, elbow and wrist pan about vertical axes (link lengths 0.13 and 0.13 m), then wrist pitch
(+ = tip down) and wrist roll. The lift moves the whole carriage up. Layouts (generator/urdf_build.py), all on the
EasyMech chassis since 2026-12-16 (the old-base layouts were deleted; git history has them):
    prototype_mono (+ _shell)  one arm, shoulder base_link (0.205, 0), zero pose +90 deg (to the left)
    prototype_dual (+ _shell)  two arms, shoulders (0.205, +-0.15), zero poses +-90 deg (straight out to their sides)
Geometry (metres):
    shoulder z         0.4655 + lift
    wrist pitch axis   0.04 m along the hand heading from the wrist pan axis, 0.0746 m below it
    TCP                0.215 m from the pitch axis along the gripper (0.085 to the roll axis + 0.130)
So with yaw psi = mount yaw + shoulder + elbow + wrist_pan, pitch theta and roll 0:
    TCP xy = wrist_pan_axis + (0.04 + 0.215 cos theta) (cos psi, sin psi)
    TCP z  = lift + 0.3909 - 0.215 sin theta   (Z0: column 20 mm lower than the old base, urdf_build EM_DZ)
No ROS / Isaac imports: usable anywhere.
"""
import math

L1, L2 = 0.13, 0.13       # was 0.18 / 0.15 until 2026-11-09
PITCH_OFF = 0.04          # wrist pan axis -> pitch axis, along the hand heading
TOOL = 0.215              # pitch axis -> TCP
Z0 = 0.4109               # TCP height at lift 0, pitch 0
D = math.radians
# per layout: side -> (shoulder x, shoulder y, arm zero-pose yaw); must match generator/urdf_build.py
LAYOUTS = {'prototype_mono': {'left': (0.205, 0.0, D(90))},                       # urdf_build EM_CX (70 mm behind the frame's front)
           'prototype_dual': {'left': (0.205, 0.15, D(90)), 'right': (0.205, -0.15, -D(90))}}   # column centred at EM_CX (lift_dual_em)
SHOULDER_LIM = {k: D(115) for k in LAYOUTS}
ELBOW_LIM = {k: D(125) for k in LAYOUTS}
ARM_GEOM = {k: (0.13, 0.4109 - 0.020) for k in LAYOUTS}                         # (L1, Z0): column 20 mm lower (urdf_build EM_DZ)
LAYOUT = 'prototype_mono'
ARM_Y = 0.15              # arm mount y (ARM_Y / SHOULDER / MOUNT_YAW are set by use(); see the end of this file)
SHOULDER = {'left': (0.155, ARM_Y), 'right': (0.155, -ARM_Y)}
MOUNT_YAW = {'left': D(90), 'right': -D(90)}


def use(layout):
    """Select the robot layout (prototype_mono / prototype_dual / their _shell versions) for fk / ik and ARM_Y, SHOULDER, MOUNT_YAW."""
    global LAYOUT, ARM_Y, SHOULDER, MOUNT_YAW, L1, Z0
    L = LAYOUTS[layout]; LAYOUT = layout
    L1, Z0 = ARM_GEOM[layout]
    SHOULDER = {s: (v[0], v[1]) for s, v in L.items()}; MOUNT_YAW = {s: v[2] for s, v in L.items()}
    ARM_Y = L['left'][1]
    LIMITS['lift'] = (LIFT_MIN.get(layout, 0.0), LIFT_MAX[layout])
    LIMITS['shoulder_pan'] = (-SHOULDER_LIM[layout], SHOULDER_LIM[layout])
    LIMITS['elbow_pan'] = (-ELBOW_LIM[layout], ELBOW_LIM[layout])


def urdf_name(layout=None, ros=False):
    """File name of a layout's URDF in ../urdf."""
    return f"mobile_manipulator_{layout or LAYOUT}{'_ros' if ros else ''}.urdf"
LIMITS = {'shoulder_pan': (-D(115), D(115)), 'elbow_pan': (-D(125), D(125)), 'wrist_pan': (-D(122), D(122)),
          'wrist_pitch': (-D(15), D(115)), 'wrist_roll': (-D(120), D(120)), 'lift': (0.0, 0.871)}
LIFT_MIN = {}                              # per layout, if a layout's lift can't go down to 0 (none now)
LIFT_MAX = {k: 0.871 for k in LAYOUTS}    # real C-Beam XLarge 1000 mm: 875 mm plate travel - 2 mm stops each end


# PRODUCT SHELL layouts (2026-12-16, urdf_build SH): same column / arms / heights as the bare-chassis layouts
for _k in ('prototype_mono', 'prototype_dual'):
    for _d in (LAYOUTS, SHOULDER_LIM, ELBOW_LIM, ARM_GEOM, LIFT_MAX):
        _d[_k + '_shell'] = _d[_k]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def fk(side, q):
    """TCP (x, y, z) and yaw in base_link for joint dict q (keys without the side prefix, plus 'lift')."""
    sx, sy = SHOULDER[side]
    a1 = MOUNT_YAW[side] + q['shoulder_pan']; a2 = a1 + q['elbow_pan']; psi = a2 + q['wrist_pan']; th = q.get('wrist_pitch', 0.0)
    r = PITCH_OFF + TOOL * math.cos(th)
    x = sx + L1 * math.cos(a1) + L2 * math.cos(a2) + r * math.cos(psi)
    y = sy + L1 * math.sin(a1) + L2 * math.sin(a2) + r * math.sin(psi)
    return x, y, q['lift'] + Z0 - TOOL * math.sin(th), wrap(psi)


def ik(side, x, y, z, yaw, pitch=0.0, elbow=None, margin=D(3)):
    """Joint dict reaching TCP (x, y, z) with heading `yaw` and pitch `pitch` (roll 0), or None.

    elbow: +1 or -1 picks the elbow bend; None tries both and returns the one with the most margin to
    the joint limits. margin: how far inside each limit a solution must stay (default 3 deg / 3 mm).
    """
    sx, sy = SHOULDER[side]
    lift = z - Z0 + TOOL * math.sin(pitch)
    r = PITCH_OFF + TOOL * math.cos(pitch)
    wx, wy = x - r * math.cos(yaw) - sx, y - r * math.sin(yaw) - sy
    d2 = wx * wx + wy * wy
    c2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c2) > 1:
        return None
    best, best_m = None, -1e9
    for e in ((elbow,) if elbow else (1, -1)):
        q2 = e * math.acos(c2)
        a1 = math.atan2(wy, wx) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))   # world heading of the upper arm
        q1 = a1 - MOUNT_YAW[side]
        q = {'shoulder_pan': wrap(q1), 'elbow_pan': q2, 'wrist_pan': wrap(yaw - a1 - q2),
             'wrist_pitch': pitch, 'wrist_roll': 0.0, 'lift': lift}
        m = min(min(v - LIMITS[k][0], LIMITS[k][1] - v) / (1.0 if k == 'lift' else 1.0) for k, v in q.items())
        lin_ok = LIMITS['lift'][0] + 0.003 <= lift <= LIMITS['lift'][1] - 0.003
        ang_ok = all(LIMITS[k][0] + margin <= v <= LIMITS[k][1] - margin for k, v in q.items() if k != 'lift')
        if lin_ok and ang_ok and m > best_m:
            best, best_m = q, m
    return best


def joint_names(side, q):
    """Prefix the arm joint names with the side ('lift' stays as it is)."""
    return {(k if k == 'lift' else f'{side}_{k}'): v for k, v in q.items()}


use('prototype_mono')
