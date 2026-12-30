"""Static head checks (head_static_cad.py), no simulator, against mini.urdf's meshes:
  1. torso: head + anchor vs the torso shell and everything else in the torso (pan servo left out: the anchor replaces it);
     the foot plate must sit ON the torso top: gap under it (sampled on a 1 mm grid of the foot's underside)
  2. the 2 torso holes the M2 x 16 go through are under the foot's holes (the shell is open there)
  3. column / top beam / carriage / drag chain at lift 0 .. 0.871
  4. both arms vs the head: random arm poses (as check_head.py)
  5. camera pose = the pan / tilt head's camera at pan 0 / tilt 50 (the default setting)
1, 3, 4 are run at camera tilt 30 / 40 / 50 / 60 / 70 (adjustable range)
Run: python checks/check_head_static.py [n_random, default 400]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401
import sys, collections
import numpy as np, trimesh
import check_head as CH
import check_chain as CC
import head_static_cad as HS
import head_cad as HC

P = HS.build()
Q0 = {'lift': 0.4, 'head_pan': 0.0, 'head_tilt': np.radians(HS.TILT)}
N_W = CC.fk('neck', Q0)                                              # neck frame N in the world (m)
S = np.diag([1e-3, 1e-3, 1e-3, 1.0])


TILT = HS.TILT                                                       # camera setting under test (main() loops over the range)


def placed_static(q):
    """head + anchor in the world for robot pose q (N = neck frame with head_pan 0), camera at TILT"""
    M = (CC.fk('neck', dict(q, head_pan=0.0)) @ S)[:3, :]
    c, p = HC.camera_solid(); F = HS.cam_frame(TILT)
    sol = dict(neck_static=P['neck_static']['solid'], anchor=P['anchor']['solid'], plug=P['plug']['solid'], sleeves=P['sleeves']['solid'], camera_fork=HS.xf(HC.fork(), F),
               gemini2=HS.xf(c, F), usb_plug=HS.xf(p, F))
    return [(n, m.transform(M)) for n, m in sol.items()]


def torso_check():
    parts = [(a, m) for a, m in CH.placed('torso', Q0) if not a.endswith('pan_servo')]
    mine = placed_static(Q0)
    bad = 0
    for n, mm in mine:
        for a, m in parts:
            v = (mm ^ m).volume() * 1e9
            if v > 0.5:
                print(f'   {n} x {a}: {v:.1f} mm3'); bad += 1
    shell = [m for a, m in parts if a.endswith('shell')][0]
    me = shell.to_mesh(); tm = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts))
    Ninv = np.linalg.inv(N_W)
    tm.apply_transform(Ninv); tm.apply_scale(1000.0)                  # torso shell in N, mm
    foot = HS.union([HS.cyl(HS.FOOT_R, 0, 1), HS.bx(*HS.TAB['x'], *HS.TAB['y'], 0, 1)])
    pts = []
    for x in np.arange(-34, 28.1, 1.0):
        for y in np.arange(-28, 28.1, 1.0):
            pts.append((x, y))
    pts = np.array([p for p in pts if foot.slice(0.5).bounds() and _inside(foot, p)])
    origins = np.c_[pts, np.full(len(pts), 0.5)]
    loc, idx, _ = tm.ray.intersects_location(origins, np.tile([0, 0, -1.0], (len(origins), 1)), multiple_hits=False)
    gap = np.full(len(pts), np.inf); gap[idx] = -loc[:, 2]   # rays start 0.5 mm up: gap = 0 - z of the first surface
    touch = np.mean(gap < 0.3) * 100; over_hole = np.mean(~np.isfinite(gap) | (gap > 3.0)) * 100
    print(f'1. torso: {bad} overlap(s); foot underside: {touch:.0f} % on the shell (gap < 0.3 mm), '
          f'{over_hole:.0f} % over the neck hole / openings, max gap where it rests {np.max(gap[np.isfinite(gap) & (gap <= 3.0)]):.2f} mm')
    for (x, y) in HS.TOP_HOLES:
        for dr, what in ((0.0, 'screw axis'), (1.6, 'under the screw head (r 1.6)')):
            o = np.array([[x + dr, y, 10.0]])
            hit = tm.ray.intersects_location(o, np.array([[0, 0, -1.0]]), multiple_hits=True)[0]
            zs = sorted(hit[:, 2], reverse=True)
            print(f'2. torso hole ({x}, {y}), {what}: shell surfaces at z {[round(z, 1) for z in zs[:3]]}')
    return bad


def _inside(foot, p):
    import manifold3d as m3
    return (foot ^ m3.Manifold.cube((0.2, 0.2, 0.2)).translate((p[0] - 0.1, p[1] - 0.1, 0.4))).volume() > 1e-4


def column():
    bad = 0
    for lift in np.arange(0.0, 0.8711, 0.05):
        q = dict(Q0, lift=float(lift))
        fixed = [x for l in ('column', 'top_beam', 'carriage') for x in CH.placed(l, q)]
        ch, _ = CC.B.drag_chain(lift); fixed.append(('drag_chain', ch))
        for n, mm in placed_static(q):
            for b, mb in fixed:
                v = (mm ^ mb).volume() * 1e9
                if v > 0.5: print(f'   lift {lift:.2f}: {n} x {b} {v:.0f} mm3'); bad += 1
    print(f'3. column / carriage / chain, lift 0..0.871: {bad} contact(s)')
    return bad


def arms(Nr):
    J = {j.get('name'): j for j in CC.B.robot.findall('joint')}
    links = sorted({j.find('child').get('link') for n, j in J.items() if n.startswith(('left_', 'right_'))})
    aj = [n for n, j in J.items() if n.startswith(('left_', 'right_')) and j.get('type') == 'revolute']
    rng = np.random.default_rng(1); hits = collections.Counter(); bad = 0
    for _ in range(Nr):
        q = dict(Q0)
        for n in aj:
            lim = J[n].find('limit'); q[n] = rng.uniform(float(lim.get('lower')), float(lim.get('upper')))
        head = placed_static(q)
        any_ = False
        for l in links:
            for a, m in CH.placed(l, q):
                for hn, hm in head:
                    if (m ^ hm).volume() > 1e-9: hits[(l, hn)] += 1; any_ = True
        bad += any_
    print(f'4. {bad} / {Nr} random arm poses touch the static head (pan / tilt head: check_head.py, same idea)')
    for k, v in hits.most_common(6): print('     ', k, v)


def camera():
    Hm = CC.fk('head', Q0)                                             # moving head's head link at pan 0 / tilt 50
    mine = N_W @ np.diag([1e-3] * 3 + [1]) @ HS.cam_frame() @ np.diag([1e3] * 3 + [1])
    c_mov = (Hm @ np.array([0, 0, HC.CAMZ / 1000, 1]))[:3]
    c_st = (N_W @ S @ HS.cam_frame() @ np.array([0, 0, HC.CAMZ, 1.0]))[:3]
    ang = np.degrees(np.arccos(np.clip((np.trace(Hm[:3, :3].T @ (N_W[:3, :3] @ HS.cam_frame()[:3, :3])) - 1) / 2, -1, 1)))
    print(f'5. camera centre vs the pan / tilt head at (0, {HS.TILT:.0f} deg): {np.linalg.norm(c_mov - c_st) * 1000:.2f} mm, {ang:.2f} deg')


if __name__ == '__main__':
    camera()
    for t in (HS.TILT_RANGE[0], 40.0, HS.TILT, 60.0, HS.TILT_RANGE[1]):   # the camera setting changes what sits where
        TILT = t
        print(f'=== camera tilt {t:.0f} deg ===')
        torso_check()
        column()
        arms(int(sys.argv[1]) if len(sys.argv) > 1 else 400)
