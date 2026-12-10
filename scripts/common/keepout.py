"""Forbidden zones for the arm (user 2026-12-08: "arm should never go there, programmatically, we create a forbidden
zone"): boxes in the base_link frame the arm must never enter. Now: one box round each lidar + its guard (EasyMech layout),
read from the layout's URDF (links lidar_* fixed to base_link), MARGIN bigger on every side and down to the floor.

Two users:
  - proto_task.Task.step_once: every motion command (planner, teleop, ACT policy, replay) passes there; a step that
    would take the arm deeper into a zone is not sent (the arm holds), and the task reports it once per entry.
  - collide.Checker (offline planner): the zones are obstacles for the arm and a carried product, so plans go round them.

    import keepout as KO
    KO.zones('prototype_mono_easymech')     # [(name, (x0, x1, y0, y1, z0, z1))]
    KO.depth(layout, q)                     # 0.0 if the arm is clear, else how deep its worst point is (m)
    KO.hits(layout, q)                      # [(zone, point)] for the points inside

The arm is modelled as spheres on the closed-form chain of scara_ik (elbow, wrist pan, pitch axis, along the gripper to
the fingertips; the gripper's spheres grow with the jaw opening). Coarse but conservative; the planner's mesh check is the
exact one. q: scara_ik joint dict (shoulder_pan, elbow_pan, wrist_pan, wrist_pitch, lift; optional 'jaw' = one jaw's
travel, m). No ROS / Isaac imports.
"""
import functools, math, os, sys
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import repo_paths as RP
import scara_ik as K

MARGIN = 0.030            # m round each lidar + guard (and above its top)
R_ARM = 0.040             # sphere radius on the arm joints (servo bodies)
R_HAND = 0.035            # gripper body (spheres end at the fingertips, not past them)
R_JAW = 0.012             # each open jaw: a sphere beside the fingertips, out by the jaw travel
PLAN_EXTRA = 0.020        # the planner keeps this much more room, so a planned move never trips the runtime guard
PITCH_DROP = 0.0746       # wrist pan axis -> pitch axis, down (scara_ik doc)
TIP = 0.012               # TCP -> fingertips


def _rpy_yaw(o):
    r = [float(v) for v in (o.get('rpy') or '0 0 0').split()]
    return r[2]


LAYOUTS = ('prototype_mono_easymech', 'prototype_dual_easymech')   # layouts with real corner lidars (the others' lidar_link is a placeholder in the base)


@functools.lru_cache(maxsize=None)
def zones(layout):
    """[(name, (x0, x1, y0, y1, z0, z1))] in base_link, from the URDF's lidar links (their cylinder / box visuals)."""
    path = RP.urdf(layout)
    if layout not in LAYOUTS or not os.path.exists(path):
        return []
    root = ET.parse(path).getroot()
    links = {l.get('name'): l for l in root.findall('link')}
    out = []
    for j in root.findall('joint'):
        ch, par = j.find('child').get('link'), j.find('parent').get('link')
        if not ch.startswith('lidar_') or ch.endswith('_scan') or par != 'base_link':
            continue
        o = j.find('origin'); jx, jy, jz = [float(v) for v in o.get('xyz').split()]; yaw = _rpy_yaw(o)
        c, s = math.cos(yaw), math.sin(yaw)
        X, Y, Z = [], [], []
        for v in links[ch].findall('visual'):
            vo = v.find('origin'); vx, vy, vz = [float(t) for t in vo.get('xyz').split()]
            g = v.find('geometry')
            if g.find('cylinder') is not None:
                r = float(g.find('cylinder').get('radius')); h = float(g.find('cylinder').get('length'))
                ex, ey, ez = r, r, h / 2
            elif g.find('box') is not None:
                sx, sy, sz = [float(t) / 2 for t in g.find('box').get('size').split()]
                ex, ey, ez = sx, sy, sz          # boxes here are axis-aligned in the lidar frame (yaw 0 / 180 only)
            else:
                continue
            bx, by = jx + c * vx - s * vy, jy + s * vx + c * vy
            X += [bx - ex, bx + ex]; Y += [by - ey, by + ey]; Z += [jz + vz - ez, jz + vz + ez]
        if X:
            out.append((ch, (min(X) - MARGIN, max(X) + MARGIN, min(Y) - MARGIN, max(Y) + MARGIN, 0.0, max(Z) + MARGIN)))
    return out


def spheres(q, side='left'):
    """[(name, (x, y, z), r)] along the arm for joint dict q (scara_ik.use(layout) must be set)."""
    sx, sy = K.SHOULDER[side]
    a1 = K.MOUNT_YAW[side] + q['shoulder_pan']; a2 = a1 + q['elbow_pan']; psi = a2 + q['wrist_pan']
    th = q.get('wrist_pitch', 0.0); jaw = max(0.0, q.get('jaw', 0.0))
    zp = q['lift'] + K.Z0; za = zp + PITCH_DROP
    ex, ey = sx + K.L1 * math.cos(a1), sy + K.L1 * math.sin(a1)
    wx, wy = ex + K.L2 * math.cos(a2), ey + K.L2 * math.sin(a2)
    px, py = wx + K.PITCH_OFF * math.cos(psi), wy + K.PITCH_OFF * math.sin(psi)
    d = (math.cos(th) * math.cos(psi), math.cos(th) * math.sin(psi), -math.sin(th))
    out = [('elbow', (ex, ey, za), R_ARM), ('wrist_pan', (wx, wy, za), R_ARM), ('wrist_pitch', (px, py, zp), R_ARM)]
    L = K.TOOL + TIP
    for f in (0.25, 0.5, 0.75, 1.0):                  # gripper body, the last sphere's surface at the fingertips
        t = f * (L - R_HAND)
        out.append((f'gripper_{int(f * 100)}', (px + t * d[0], py + t * d[1], zp + t * d[2]), R_HAND))
    t = L - R_JAW; side_ = (-math.sin(psi), math.cos(psi), 0.0)     # jaws open across the gripper (roll 0)
    for sg, nm in ((1, 'jaw_left'), (-1, 'jaw_right')):
        o = sg * (jaw + 0.010)
        out.append((nm, (px + t * d[0] + o * side_[0], py + t * d[1] + o * side_[1], zp + t * d[2]), R_JAW))
    return out


def _depth_box(p, r, b):
    """How far sphere (p, r) reaches into box b (m); <= 0 = clear."""
    x0, x1, y0, y1, z0, z1 = b
    dx = max(x0 - p[0], 0.0, p[0] - x1); dy = max(y0 - p[1], 0.0, p[1] - y1); dz = max(z0 - p[2], 0.0, p[2] - z1)
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    if dist > 0.0:
        return r - dist
    return r + min(p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1], p[2] - z0, z1 - p[2])   # centre inside


def depth(layout, q, side='left'):
    """0.0 if every arm sphere is clear of every zone, else the deepest reach into one (m)."""
    Z = zones(layout)
    if not Z:
        return 0.0
    return max([0.0] + [_depth_box(p, r, b) for _, p, r in spheres(q, side) for _, b in Z])


def hits(layout, q, side='left'):
    """[(zone name, arm point name)] for the arm points inside a zone."""
    return [(zn, pn) for pn, p, r in spheres(q, side) for zn, b in zones(layout) if _depth_box(p, r, b) > 0.0]


def boxes(layout, extra=PLAN_EXTRA):
    """The zones as (name, centre, size) boxes for collide.Checker, `extra` bigger on every side but the floor."""
    out = []
    for n, b in zones(layout):
        x0, x1, y0, y1, z0, z1 = b[0] - extra, b[1] + extra, b[2] - extra, b[3] + extra, b[4], b[5] + extra
        out.append((f'KEEPOUT_{n}', ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0)))
    return out
