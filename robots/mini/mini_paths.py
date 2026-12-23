"""Import paths for the mini's scripts (2026-12-23: robots/mini split into model/ export/ checks/ sim/ tools/).

Every script starts with a line that puts robots/mini on sys.path and imports this module; it adds every subfolder and
the shared CAD helpers (mobile_manipulator_description/generator: lib, hw, voxel_fea, stlio, ...), so scripts import
each other by name wherever they live. The robot model (mini.urdf, leader.urdf, meshes/) stays in robots/mini itself.
"""
import os, sys

MINI = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(MINI, '..', '..'))
GEN = os.path.join(REPO, 'mobile_manipulator_description', 'generator')
SUBS = ('model', 'export', 'checks', 'sim', 'tools')

for p in [GEN] + [os.path.join(MINI, s) for s in reversed(SUBS)]:
    if p not in sys.path:
        sys.path.insert(0, p)
