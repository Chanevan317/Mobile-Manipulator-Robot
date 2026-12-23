"""Drive gains for the mini robot in Isaac Sim: THE place for them (view_mini.py, isaac_test_mini.py).
SI units: (kind, kp, kd, max force / torque). STS3215 C001 7.4 V direct: kp 20 N m/rad, kd 0.8, 1.9 N m (the repo's
drives.py values). Through a 2:1 gear (shoulder pitch, shoulder roll, elbow): torque x 2, so kp x 4 and kd x 4 at the joint
(the servo's own stiffness seen through the gear), cap 3.8 N m. Head: C046 pan ~0.8 N m, C044 tilt ~1.0 N m."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import math

GEARED = ('shoulder_pitch', 'shoulder_roll', 'elbow_pitch')


def gains(n):
    if 'roller' in n: return ('angular', 0.0, 0.0, 0.0)            # passive mecanum rollers
    if n.startswith('wheel'): return ('angular', 0.0, 2.0, 6.0)      # velocity-driven wheels; here held by damping
    if n == 'lift': return ('linear', 100000.0, 2000.0, 2000.0)
    if n == 'head_pan': return ('angular', 20.0, 0.8, 0.8)
    if n == 'head_tilt': return ('angular', 20.0, 0.8, 1.0)
    if n.endswith(GEARED): return ('angular', 80.0, 3.2, 3.8)
    return ('angular', 20.0, 0.8, 1.9)


def apply(stage, top, targets=None):
    """force drives with these gains on every revolute / prismatic joint under prim path `top`; targets in deg / m"""
    from pxr import UsdPhysics
    targets = targets or {}
    n = 0
    for prim in stage.Traverse():
        if not str(prim.GetPath()).startswith(top + '/'): continue
        if not (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)): continue
        kind, kp, kd, fm = gains(prim.GetName())
        if kind == 'angular': kp, kd = kp * math.pi / 180, kd * math.pi / 180      # USD angular gains are per degree
        d = UsdPhysics.DriveAPI.Apply(prim, kind); d.CreateTypeAttr().Set('force')
        d.CreateStiffnessAttr().Set(kp); d.CreateDampingAttr().Set(kd); d.CreateMaxForceAttr().Set(fm)
        d.CreateTargetPositionAttr().Set(float(targets.get(prim.GetName(), 0.0))); n += 1
    return n
