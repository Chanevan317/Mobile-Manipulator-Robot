"""Mini LEADER arms v1: writes leader.urdf + meshes/leader/ from the printable parts in leader_cad.py.
Run: python build_leader.py (a few seconds). Design notes: leader_cad.py docstring and CAD/mini_leader/README.md.

The leader is a 1:1 kinematic copy of the follower: same joint names, positions, axes and limits, so every leader angle
is sent to the follower as it is. Gripper: the follower's twin claw as a pinch (crank_a / crank_b / rocker_a / rocker_b /
finger_a / finger_b, the same 6 joints, all at the same q in 0 .. 47.8 deg); the AS5600 reads crank_a.
Units: metres. Leader torso frame = the follower's torso frame (x forward, z up); the desk under it."""
import os, math, struct, numpy as np
import xml.etree.ElementTree as ET
import leader_cad as L
from lib import xf, box, union
HERE = os.path.dirname(os.path.abspath(__file__))
MESH = os.path.join(HERE, 'meshes', 'leader'); os.makedirs(MESH, exist_ok=True)
WHITE, DARK, ALU, WOOD, GREEN = '0.90 0.90 0.89 1', '0.20 0.21 0.23 1', '0.72 0.74 0.77 1', '0.55 0.42 0.30 1', '0.10 0.55 0.30 1'
RHO = 781.0                                # kg/m3 printed (effective, as the follower estimate)
DEG = math.pi / 180
DESK_H = 0.75                              # desk top above the floor; the torso frame is -L.TABLE_Z (mm) above the desk
ENC_KG = 0.004                             # AS5600 board + magnet + 2 friction screws per knuckle
GEARS = ('crank_a', 'crank_b')             # carry the 26 T sectors: PETG (gears are PETG, everything else PLA+)
MIR = np.diag([1.0, -1.0, 1.0, 1.0])


def mir(s): return xf(s, MIR)


def write_stl(man, path):
    mm = man.to_mesh(); v = np.asarray(mm.vert_properties)[:, :3]; t = np.asarray(mm.tri_verts)
    Tr = v[t]; n = np.cross(Tr[:, 1] - Tr[:, 0], Tr[:, 2] - Tr[:, 0])
    with open(path, 'wb') as f:
        f.write(b'\0' * 80); f.write(struct.pack('<I', len(Tr)))
        rec = np.zeros(len(Tr), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
        rec['n'] = n; rec['v'] = Tr.reshape(-1, 9); f.write(rec.tobytes())


def as5600_boards():
    """board visuals (mm) per link: in every cup's pocket (chip side on the floor) + the pinch board in the front plate"""
    B = {}
    brd = box(-11.5, 11.5, -11.5, 11.5, -L.BORE_D - L.FLOOR - 2.5, -L.BORE_D - L.FLOOR - 0.9)
    for j, par, ch, o, ax, lo, hi, s in L.CHAIN:
        B.setdefault(par, []).append(xf(brd, L.axis_frame(ax, s, o)))
    x0 = L.X_FP[0] + 3.1 + L.FLOOR + 0.9
    B.setdefault('hand', []).append(box(x0, x0 + 1.6, L.GP - 11.5, L.GP + 11.5, L.ZP - 11.5, L.ZP + 11.5))
    return {k: union(v) for k, v in B.items()}


robot = ET.Element('robot', name='mini_leader')
f3 = lambda v: ' '.join(f'{x:.5f}' for x in v)
MASS = {}


def add_link(name, parts, extra_kg=0.0):
    """parts: [(name, solid in mm, rgba, printed?)]"""
    l = ET.SubElement(robot, 'link', name=name)
    sol = [(pn, s.scale((0.001, 0.001, 0.001)), c, pr) for pn, s, c, pr in parts]
    mass = sum(s.volume() * RHO for _, s, _, pr in sol if pr) + extra_kg
    if name == 'leader_torso': mass = 5.0
    mass = max(mass, 0.003)
    bb = union([s for _, s, _, _ in sol]).bounding_box(); lo, hi = np.array(bb[:3]), np.array(bb[3:])
    com, (a, b, c) = (lo + hi) / 2, np.maximum(hi - lo, 0.01)
    i = ET.SubElement(l, 'inertial'); ET.SubElement(i, 'origin', xyz=f3(com), rpy='0 0 0')
    ET.SubElement(i, 'mass', value=f'{mass:.4f}')
    ET.SubElement(i, 'inertia', ixx=f'{mass * (b * b + c * c) / 12:.3e}', iyy=f'{mass * (a * a + c * c) / 12:.3e}',
                  izz=f'{mass * (a * a + b * b) / 12:.3e}', ixy='0', ixz='0', iyz='0')
    for k, (pn, s, col, _) in enumerate(sol):
        fn = f'{name}__{pn}_{k}.stl'; write_stl(s, os.path.join(MESH, fn))
        v = ET.SubElement(l, 'visual', name=f'{pn}_{k}'); ET.SubElement(v, 'origin', xyz='0 0 0', rpy='0 0 0')
        ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh', filename=f'meshes/leader/{fn}')
        ET.SubElement(ET.SubElement(v, 'material', name=f'{name}_{pn}_{k}_m'), 'color', rgba=col)
    MASS[name] = mass


def add_joint(name, typ, parent, child, xyz, rpy=(0, 0, 0), axis=None, lo=None, hi=None):
    j = ET.SubElement(robot, 'joint', name=name, type=typ)
    ET.SubElement(j, 'parent', link=parent); ET.SubElement(j, 'child', link=child)
    ET.SubElement(j, 'origin', xyz=f3(xyz), rpy=f3(rpy))
    if typ != 'fixed':
        ET.SubElement(j, 'axis', xyz=' '.join(f'{v:g}' for v in axis))
        ET.SubElement(j, 'limit', lower=f'{lo * DEG:.5f}', upper=f'{hi * DEG:.5f}', effort='0.5', velocity='6.0')
        ET.SubElement(j, 'dynamics', damping='0.0', friction='0.0')


if __name__ == '__main__':
    for f in os.listdir(MESH): os.remove(os.path.join(MESH, f))
    P, extra = L.build()
    boards = as5600_boards()
    by_link = {}
    for pn, (ln, s) in P.items():
        by_link.setdefault(ln, []).append((pn, s, DARK if pn in GEARS else WHITE, True))
    for ln, s in boards.items():
        by_link.setdefault(ln, []).append(('as5600', s, GREEN, False))
    # station: the yoke holds both shoulder cups (right = mirror of the left), 2020 post + desk (visual only)
    z0 = L.TABLE_Z + 8.0
    post = box(L.POST_X - 10, L.POST_X + 10, -10, 10, z0, z0 + L.POST_L)
    # desk: near edge 30 mm in front of the shoulder axes; the operator STANDS at it, shoulders 0.16 m behind and 0.16 m
    # above the leader's shoulder joints (leader_ergo.py)
    desk = union([box(L.DESK_X, L.DESK_X + 600.0, -500.0, 500.0, L.TABLE_Z - 25.0, L.TABLE_Z)] +
                 [box(sx - 20, sx + 20, sy - 20, sy + 20, L.TABLE_Z - DESK_H * 1000, L.TABLE_Z - 25.0)
                  for sx in (L.DESK_X + 40.0, L.DESK_X + 560.0) for sy in (-460.0, 460.0)])
    torso = []
    for pn, s, c, pr in by_link['torso']:
        torso.append((pn, union([s, mir(s)]) if pn == 'as5600' else s, c, pr))
    torso += [('post_2020', post, ALU, False), ('desk', desk, WOOD, False)]
    ET.SubElement(robot, 'link', name='leader_floor')
    add_link('leader_torso', torso)
    add_joint('leader_desk', 'fixed', 'leader_floor', 'leader_torso', (0.0, 0.0, DESK_H - L.TABLE_Z / 1000))
    for side, m in (('left', 1), ('right', -1)):
        g = (lambda s: s) if m > 0 else mir
        prev = 'leader_torso'
        for j, par, ch, o, ax, lo, hi, s in L.CHAIN:
            nm = f'leader_{side}_{ch}'
            add_link(nm, [(pn, g(sol), c, pr) for pn, sol, c, pr in by_link[ch]], extra_kg=ENC_KG + (0.006 if ch == 'hand' else 0.0))
            if m < 0 and ax == 'x': lo, hi = -hi, -lo                   # right arm: mirrored roll / pan ranges (as the follower)
            add_joint(f'{side}_{j}', 'revolute', prev, nm, (o[0] / 1000, m * o[1] / 1000, o[2] / 1000), axis=L.AXV[ax], lo=lo, hi=hi)
            prev = nm
        hand = prev
        for ch, par, O, sg in L.grip_joints():                         # the follower's 6 gripper joints
            roll = math.atan2(O[2, 1], O[1, 1]); p = O[:3, 3] / 1000
            add_link(f'leader_{side}_{ch}', [(pn, g(sol), c, pr) for pn, sol, c, pr in by_link[ch]],
                     extra_kg=0.003 if ch.startswith('finger') else 0.0)   # finger: + lock screw / pins
            add_joint(f'{side}_{ch}', 'revolute', hand if par == 'hand' else f'leader_{side}_{par}', f'leader_{side}_{ch}',
                      (p[0], m * p[1], p[2]), (m * roll, 0, 0), (m * sg, 0, 0), 0.0, L.JAW_MAX)
    ET.indent(robot)
    ET.ElementTree(robot).write(os.path.join(HERE, 'leader.urdf'), xml_declaration=True, encoding='utf-8')
    arm = sum(v for k, v in MASS.items() if k.startswith('leader_left'))
    print('leader.urdf written;', len(os.listdir(MESH)), 'meshes; one arm', f'{arm * 1000:.0f} g (estimate)')
    for k, v in MASS.items():
        if k.startswith('leader_left'): print(f'  {k:26s} {v * 1000:6.1f} g')

