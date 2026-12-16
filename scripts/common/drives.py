"""Joint drive settings for the picking robot in Isaac Sim. The single place where gains live.

Isaac Sim's URDF importer creates *acceleration* drives with its own default stiffness and
ignores the gains we want. `apply_drives()` overwrites every revolute/prismatic joint of the
imported robot with a *force* drive (torque = kp * error + kd * velocity error), clamped at
max_force. Call it right after the import, before the simulation starts.

Gains below are in SI units: N m/rad and N m s/rad for revolute joints, N/m and N s/m for
prismatic ones. USD stores angular gains per DEGREE; `apply_drives()` converts.
"""
import math

DEG = math.pi / 180.0
LAYOUT = 'prototype_mono'   # set_layout(): every layout uses the same STS3215 gains (the parked ring's geared
                            # shoulder gains went with its layout, 2026-12-16)


def set_layout(layout):
    global LAYOUT
    LAYOUT = layout


def gains(name):
    """Return (kind, kp, kd, max_force) in SI units for a joint name."""
    if 'roller' in name:                       return ('angular', 0.0, 0.0, 0.0)       # passive mecanum rollers
    # planar base (urdf_variants.planar_base, arm training): stiff, ~25 kg moving; critically damped-ish
    if name in ('base_x', 'base_y'):           return ('linear', 100000.0, 3000.0, 1000.0)
    if name == 'base_yaw':                     return ('angular', 20000.0, 400.0, 500.0)
    if name.startswith('wheel'):               return ('angular', 0.0, 2.0, 6.0)       # velocity-driven wheels
    if name == 'lift':                         return ('linear', 100000.0, 2000.0, 300.0)  # lead-screw lift: stiff
    if 'finger' in name:                       return ('linear', 2000.0, 100.0, 80.0)
    if 'shoulder' in name:                     return ('angular', 40.0, 1.5, 1.9)      # STS3215; stiffer: it swings the whole arm
    return ('angular', 20.0, 0.8, 1.9)                                                 # STS3215 7.4 V, SO-100 version (every other arm joint)


def rate_limit(previous, target, max_speed, dt, margin=0.9):
    """Move each joint target from `previous` toward `target` by at most margin * max_speed * dt.

    Use this on every command you send: a real servo or lead-screw lift ramps too. It also avoids a PhysX
    problem: when a joint is asked to move faster than its speed limit (physxJoint:maxJointVelocity, from
    the URDF velocity) while the base is free, the lift crawls at about 5 mm/s instead of 50 mm/s.
    Works on numpy arrays (or floats). max_speed comes from Articulation.dof_properties['maxVelocity'].
    """
    import numpy as np
    step = margin * np.asarray(max_speed) * dt
    return np.asarray(previous) + np.clip(np.asarray(target) - np.asarray(previous), -step, step)


def apply_drives(stage, root_path, layout=None):
    """Set a force drive with our gains on every revolute/prismatic joint under root_path.

    Returns {joint name: UsdPhysics.DriveAPI}, so callers can set targets on it.
    """
    from pxr import UsdPhysics
    if layout: set_layout(layout)
    root = '/' + root_path.strip('/').split('/')[0]
    drives = {}
    for prim in stage.Traverse():
        if not str(prim.GetPath()).startswith(root + '/'):
            continue
        if not (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)):
            continue
        name = prim.GetName()
        kind, kp, kd, fmax = gains(name)
        if kind == 'angular':                  # USD: per degree
            kp, kd = kp * DEG, kd * DEG
        drv = UsdPhysics.DriveAPI.Apply(prim, kind)
        drv.CreateTypeAttr().Set('force')
        drv.CreateStiffnessAttr().Set(kp)
        drv.CreateDampingAttr().Set(kd)
        drv.CreateMaxForceAttr().Set(fmax)
        drives[name] = drv
    return drives
