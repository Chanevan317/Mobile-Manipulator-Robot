"""Mini LEADER arms (v2): writes leader.urdf + meshes/leader/ from the printable parts in leader_cad.py.
Run: python model/build_leader.py (a few seconds). Design notes: leader_cad.py docstring and CAD/mini/leader/README.md.

The leader is a 1:1 kinematic copy of the follower: same joint names, positions, axes and limits, so every leader angle
is sent to the follower as it is. Gripper: the follower's twin claw as a pinch (crank_a / crank_b / rocker_a / rocker_b /
finger_a / finger_b, the same 6 joints, all at the same q in 0 .. 47.8 deg); the AS5600 reads crank_a.
Units: metres. Leader torso frame = the follower's torso frame (x forward, z up); the desk under it."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, math, struct, numpy as np
import xml.etree.ElementTree as ET
import leader_cad as L
from lib import xf, box, union
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESH = os.path.join(HERE, 'meshes', 'leader'); os.makedirs(MESH, exist_ok=True)
WHITE, DARK, ALU, WOOD, GREEN = '0.90 0.90 0.89 1', '0.20 0.21 0.23 1', '0.72 0.74 0.77 1', '0.55 0.42 0.30 1', '0.10 0.55 0.30 1'
PCB_BLK, CHIP, MAGNET, CABLE, CAPC = '0.08 0.08 0.09 1', '0.02 0.02 0.02 1', '0.55 0.57 0.60 1', '0.05 0.05 0.06 1', '0.30 0.55 0.85 1'
PICO_G, MUX_B, AMS_B, PERF, USBC = '0.10 0.45 0.20 1', '0.15 0.25 0.65 1', '0.10 0.35 0.75 1', '0.70 0.55 0.30 1', '0.75 0.75 0.78 1'
RHO = 781.0                                # kg/m3 printed (effective, as the follower estimate)
DEG = math.pi / 180
DESK_H = 0.75                              # desk top above the floor; the torso frame is -L.TABLE_Z (mm) above the desk
ENC_KG = 0.006                             # AS5600 board + magnet + cap screws + 2 friction screws + cable per knuckle
GEARS = ('crank_a', 'crank_b')             # carry the 26 T sectors: PETG (gears are PETG, everything else PLA+)
MIR = np.diag([1.0, -1.0, 1.0, 1.0])


def profile_2020(length):
    """standard 20 x 20 B-type (6 mm slot) aluminium profile along +z, centred on x = y = 0, mm: a T-slot in each face
    (6.2 mm opening, 1.8 mm lips, 11 mm wide undercut, 6.1 mm deep), 4.2 mm centre bore, 0.5 mm corner rounds"""
    import manifold3d as m3
    CS = m3.CrossSection
    sq = CS.square((20.0, 20.0), True)
    slot = CS.square((6.2, 2.0), True).translate((0, 9.0)) + CS.hull(CS.square((11.0, 0.01), True).translate((0, 8.2)) +
                                                                     CS.square((11.0, 0.01), True).translate((0, 6.2)) +
                                                                     CS.square((5.6, 0.01), True).translate((0, 3.9)))
    cut = CS.circle(2.1, 32)
    for k in range(4): cut = cut + slot.rotate(90.0 * k)
    return m3.Manifold.extrude(sq - cut, length)


def mir(s): return xf(s, MIR)


def write_stl(man, path):
    mm = man.to_mesh(); v = np.asarray(mm.vert_properties)[:, :3]; t = np.asarray(mm.tri_verts)
    Tr = v[t]; n = np.cross(Tr[:, 1] - Tr[:, 0], Tr[:, 2] - Tr[:, 0])
    with open(path, 'wb') as f:
        f.write(b'\0' * 80); f.write(struct.pack('<I', len(Tr)))
        rec = np.zeros(len(Tr), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
        rec['n'] = n; rec['v'] = Tr.reshape(-1, 9); f.write(rec.tobytes())


def encoder_parts():
    """{link: [(name, solid mm, rgba)]}: the AS5600 boards (PCB + chip) under every cup / in the front plate, the
    magnets in the spigot tips / crank_a stub, the cable bundles in the channels (left arm; torso = left side)"""
    E = {}
    pcb = box(-L.EB_W / 2, L.EB_W / 2, -L.EB_W / 2, L.EB_W / 2, L.Z_EB, L.Z_EB + L.EB_T)
    chip = box(-2.5, 2.5, -3.1, 3.1, L.Z_EB + L.EB_T, L.Z_EB + L.EB_T + 1.5)
    mag = L.cyl(3.0, -L.SPIG_L + 0.05, -L.SPIG_L + 2.55)
    def add(ln, nm, sol, c): E.setdefault(ln, []).append((nm, sol, c))
    for j, par, ch, o, ax, lo, hi, s in L.CHAIN:
        F = L.axis_frame(ax, s, o)
        add(par, f'enc_pcb_{j}', xf(pcb, F), PCB_BLK); add(par, f'enc_chip_{j}', xf(chip, F), CHIP)
        add(ch, f'magnet_{j}', xf(mag, L.axis_frame(ax, s, (0, 0, 0))), MAGNET)
    Fg = L.grip_enc_frame()
    add('hand', 'enc_pcb_grip', xf(pcb, Fg), PCB_BLK); add('hand', 'enc_chip_grip', xf(chip, Fg), CHIP)
    add('crank_a', 'magnet_grip', xf(L.cyl(3.0, -2.5, 0.0), L.basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (L.X_MID[1] + 3.3, L.GP, L.ZP))), MAGNET)
    for ln, path in list(L.ARM_PATHS.items()) + [('hand', L.HAND_PATH)]:
        n = L.NCAB[ln]
        add(ln, 'cables', L.sweep(path, L.PACK[n - 1] * L.CBL_D / 2, 12), CABLE)
    return E


def case_parts():
    """electronics in the yoke's case (torso frame, mm): Pico, 2 x TCA9548A, AMS1117-3.3, power strip, USB cable, the
    cables from the entries to the muxes"""
    xi = L.CASE_X[0] + L.CW; P = []
    xp = xi + L.STANDOFF
    P += [('pico_pcb', box(xp, xp + 1.0, *L.PICO['y'], *L.PICO['z']), PICO_G),
          ('pico_rp2040', box(xp + 1.0, xp + 1.9, -3.5, 3.5, 138.0, 145.0), CHIP),
          ('pico_usb', box(xp + 1.0, xp + 3.8, -4.0, 4.0, L.PICO['z'][0] - 1.3, L.PICO['z'][0] + 4.0), USBC)]
    ux = xp + 1.0 + 1.5
    P += [('usb_plug', box(ux - 4.0, ux + 4.0, -5.5, 5.5, L.CASE_Z[0] - 6.0, L.PICO['z'][0] - 1.3), CABLE),
          ('usb_cable', L.sweep([(ux, 0, L.CASE_Z[0] - 6.0), (ux, 0, L.CASE_Z[0] - 40.0), (L.POST_X + 13.0, 0, L.CASE_Z[0] - 80.0),
                                 (L.POST_X + 13.0, 0, L.TABLE_Z + 40.0)], 2.0, 12), CABLE)]
    for k, d in enumerate(L.TCA):
        P += [(f'tca9548a_{k}', box(xi + 2.0, xi + 3.6, *d['y'], *d['z']), MUX_B),
              (f'tca_chip_{k}', box(xi + 3.6, xi + 4.6, sum(d['y']) / 2 - 3.8, sum(d['y']) / 2 + 3.8, sum(d['z']) / 2 - 3.0, sum(d['z']) / 2 + 3.0), CHIP),
              (f'tca_pins_{k}', union([box(xi + 3.6, xi + 11.6, d['y'][0] + 1.0, d['y'][1] - 1.0, zz - 1.2, zz + 1.2) for zz in (d['z'][0] + 1.5, d['z'][1] - 1.5)]), CHIP)]
    P += [('ams1117', box(xi + 2.0, xi + 3.6, *L.AMS['y'], *L.AMS['z']), AMS_B),
          ('ams1117_reg', box(xi + 3.6, xi + 8.1, sum(L.AMS['y']) / 2 - 3.3, sum(L.AMS['y']) / 2 + 3.3, L.AMS['z'][0] + 1.0, L.AMS['z'][1] - 1.0), CHIP),
          ('power_strip', box(xi + 2.0, xi + 3.6, *L.STRIP['y'], *L.STRIP['z']), PERF)]
    cab = []
    for sg in (1, -1):                       # bundle in through the side wall -> its mux; shoulder-pitch board cable -> mux
        d = L.TCA[0 if sg > 0 else 1]; ty = abs(sum(d['y']) / 2)
        cab.append(L.sweep([(86.0, sg * (L.CASE_Y + 1.0), 140.0), (90.0, sg * (L.CASE_Y - 12.0), 140.0), (95.0, sg * (ty + 8.0), 142.0), (95.0, sg * ty, d['z'][0] - 2.0)], 4.0, 12))
        cab.append(L.sweep([(L.CASE_X[0] - 2.0, sg * 62.0, 140.0), (88.0, sg * 58.0, 140.0), (93.0, sg * (ty + 4.0), d['z'][0] - 2.0)], 1.5, 12))
    P += [('case_cables', union(cab), CABLE)]
    return P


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
    by_link = {}
    for pn, (ln, s) in P.items():
        by_link.setdefault(ln, []).append((pn, s, DARK if pn in GEARS else CAPC if pn.startswith('cap_') else WHITE, True))
    for ln, lst in encoder_parts().items():
        for nm, sol, c in lst: by_link.setdefault(ln, []).append((nm, sol, c, False))
    for nm, sol, c in case_parts(): by_link['torso'].append((nm, sol, c, False))
    import leader_controls as LC                                        # controls: case buttons / LED / buzzer / GX12 / input board,
    for nm, sol, c in LC.case_parts(): by_link['torso'].append((nm, sol, c, False))   # pedal tray on the floor, e-stop on the desk
    for nm, sol, c in LC.scene_parts(L.TABLE_Z - DESK_H * 1000): by_link['torso'].append((nm, sol, c, False))
    # station: the yoke holds both shoulder cups (right = mirror of the left), 2020 post + desk (visual only)
    z0 = L.POST_Z0
    post = profile_2020(L.POST_L).translate((L.POST_X, 0, z0))
    # desk: near edge 30 mm in front of the shoulder axes; the operator STANDS at it, shoulders 0.16 m behind and 0.16 m
    # above the leader's shoulder joints (leader_ergo.py)
    desk = union([box(L.DESK_X, L.DESK_X + 600.0, -500.0, 500.0, L.TABLE_Z - 25.0, L.TABLE_Z)] +
                 [box(sx - 20, sx + 20, sy - 20, sy + 20, L.TABLE_Z - DESK_H * 1000, L.TABLE_Z - 25.0)
                  for sx in (L.DESK_X + 40.0, L.DESK_X + 560.0) for sy in (-460.0, 460.0)])
    torso = []
    for pn, s, c, pr in by_link['torso']:
        torso.append((pn, union([s, mir(s)]) if (pn.startswith(('enc_', 'cap_')) or pn == 'cables') else s, c, pr))
    torso += [('post_2020', post, ALU, False), ('foot_brackets', L.foot_brackets(), ALU, False), ('desk', desk, WOOD, False)]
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

