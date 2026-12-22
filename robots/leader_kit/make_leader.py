"""Generate + check a leader (both arms) for any robot from a settings file: python make_leader.py robots/<name>.json

Settings: urdf, root (link the station is fixed to), scale (leader size / robot size), anchor (station point, mm in the
root frame AFTER scaling), arms: {left/right: {joints: [...], hand: {link, rpy (deg), xyz (mm, scaled frame)}, mirror}}.
Writes CAD/leader_kit/<name>/: print_ready_stl/, report.md, preview.png, leader_settings.json (joint order, signs,
limits for the Pico / PC software)."""
import os, sys, json, math, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import kit as K
import chain as C
import leader_cad as L
from lib import M, box, cyl, union, xf, basis, T, Rx, Ry, Rz, mesh_arrays, print_mesh
from stlio import write_stl
sys.path.insert(0, os.path.join(HERE, '..', 'mini'))
from export_leader import on_bed

SIGMA = 20.0          # MPa, printed PLA across layers (conservative)
HW_G = 8.0            # g per module: AS5600 board, magnet, 3 inserts, 3 screws
G = 9.81


def rot_line(p, a, q):
    R = np.eye(4); R[:3, :3] = C.axang(a, q)
    return T(*p) @ R @ T(*(-np.asarray(p)))


def build(cfg):
    U = C.URDF(cfg['urdf']); sc = cfg['scale']
    K.parts()
    hand_local = L.hand_parts(K.box(-16.0, -1.0, -13.5, 13.5, -13.5, 13.5))
    hs = K.SOCK / 2 + K.PLAY
    hand_sock = basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (-16.0, 0, 0))     # z into the socket (+x), screw along z
    hcut = union([K.xf(K.box(-hs, hs, -hs, hs, -0.1, K.SOCK_D), hand_sock),
                  K.screw_cut((-11.0, 0, -13.5), (0, 0, 1), 'M3', 21.0),
                  K.insert_cut((-11.0, 0, 13.5), (0, 0, -1), 'M3', length=5.7)])
    hand_unit = union([v for k, v in hand_local.items() if not k.startswith('_')]) - hcut
    hand_print = {k: (v - hcut if k == 'hand' else v) for k, v in hand_local.items() if not k.startswith('_')}
    anchor = np.array(cfg['anchor'], float)
    import follower as FO
    fo = FO.Follower(U, cfg['root'], {s_: a_['joints'] for s_, a_ in cfg['arms'].items()}, sc)
    print('follower envelopes:', {k: round(v.volume() / 1000) for k, v in fo.env.items()}, 'cm3; meshes not closed:', fo.hulls)
    arms = {}; bodies = {}
    st = []; st_socks = []
    for side, a in cfg['arms'].items():
        J = C.chain(U, cfg['root'], a['joints'], sc)
        h = a['hand']
        HF = U.frame(cfg['root'], h['link'], scale=sc)
        R = np.eye(4); R[:3, :3] = C.rpy(*[math.radians(v) for v in h.get('rpy', (0, 0, 0))]); R[:3, 3] = h.get('xyz', (0, 0, 0))
        HF = HF @ R
        Mi = np.diag([1.0, -1.0, 1.0, 1.0]) if a.get('mirror') else np.eye(4)
        hsock = Mi @ hand_sock @ Mi                     # mirrored hand: its socket frame mirrored (stays right-handed)
        hand_w = K.xf(K.xf(hand_unit, Mi), HF)
        A = dict(J=J, HF=HF, hsock=hsock, Mi=Mi, F=[], links={}, layout=[])
        arms[side] = A
        place_arm(side, A, anchor, st, bodies, hand_w, fo.env, a.get('adjust', {}))
        st_socks.append(station_sock(anchor, (A['F'][0] @ K.CUP_SOCK)[:3, 3]))
    hs_ = K.SOCK / 2 + K.PLAY
    blk = box(anchor[0] - 20, anchor[0] + 20, anchor[1] - 20, anchor[1] + 20, anchor[2] - 20, anchor[2] + 20)
    blk = blk - union([K.xf(box(-hs_, hs_, -hs_, hs_, -0.1, K.SOCK_D), S_) for S_ in st_socks])
    bodies[('station', -1)] = union(st + [blk])
    return U, arms, bodies, hand_print, fo


def station_sock(anchor, target):
    d = K._unit(target - anchor); x = K._perp(d, (0, 0, 1)); z = -d; y = np.cross(z, x)
    return basis(tuple(x), tuple(y), tuple(z), tuple(anchor + d * 20.0))


def _clash(a_list, b_list):
    v = 0.0
    for a in a_list:
        A_ = np.array(a.bounding_box())
        for b in b_list:
            B_ = np.array(b.bounding_box())
            if (A_[:3] > B_[3:]).any() or (B_[:3] > A_[3:]).any(): continue
            v += (a ^ b).volume()
    return v


def _samples(j, n=7):
    return np.linspace(j['lower'], j['upper'], n)


def _rand_clash(J, k, G, done, rng, N=12):
    """G rides on joint k (all joints 0..k move): random poses vs the arm's own bodies 0..k-2 (body k-1 moves only
    through joint k relative to G: covered by the sweep)"""
    if k < 2: return 0.0
    v = 0.0
    for _ in range(N):
        q = [rng.uniform(J[i]['lower'], J[i]['upper']) for i in range(k + 1)]
        Ts = []; Tc = np.eye(4)
        for i in range(k + 1): Tc = Tc @ rot_line(J[i]['point'], J[i]['axis'], q[i]); Ts.append(Tc)
        Gw = [g.transform(Ts[k][:3, :]) for g in G]
        v += _clash(Gw, [done[i].transform(Ts[i][:3, :]) for i in range(k - 1)])
    return v


TS = sorted(np.arange(-48.0, 49.0, 8.0), key=abs)
THS = np.radians(np.arange(0.0, 360.0, 45.0))


def _out(solids, env):
    if env is None: return sum(s.volume() for s in solids)
    return sum((s - env).volume() for s in solids)


def place_arm(side, A, anchor, st, bodies, hand_w, env, adjust):
    """greedy layout, joint by joint: slide t along the axis x turn of the socket block about it; each candidate builds
    the real link from the upstream socket and is checked against everything upstream while the upstream joint sweeps
    its range (7 samples); the last joint also carries the hand (checked over its own range)."""
    J = A['J']; n = len(J)
    A['bodies_k'] = []                         # bodies 0.. of this arm as they are completed (index = joint)
    rng_l = np.random.default_rng(7)
    upstream = list(st)                        # static solids (station + other arm's station parts + bodies 0..m-2)
    prev_spig = None
    for m, j in enumerate(J):
        p, a = j['point'], j['axis']
        nxt = J[m + 1]['point'] if m + 1 < n else (A['HF'] @ A['hsock'])[:3, 3]
        prv = A['F'][-1][:3, 3] if A['F'] else anchor
        z = a if ((nxt - p) @ a - (prv - p) @ a) >= 0 else -a
        xh0 = prv - p; xh0 = xh0 - z * (xh0 @ z)
        if np.linalg.norm(xh0) < 1e-3: xh0 = K._perp(z, (0, 0, 1))
        xh0 = K._unit(xh0)
        best = None
        adj = adjust.get(j['name'], {})               # per-robot adjustments (settings file)
        via = adj.get('via', ()); hvia = adj.get('hand_via', ())
        ts = [float(adj['slide'])] if 'slide' in adj else TS
        ths = [math.radians(adj['turn'])] if 'turn' in adj else THS
        for t in ts:
            found = None
            for th in ths:
                xh = C.axang(z, th) @ xh0
                F = K.frame_on_axis(p, z, xh, t)
                cup, sp, cap = K.module_solids(F)
                if m == 0:
                    lk, pts = K.link_solid(station_sock(anchor, (F @ K.CUP_SOCK)[:3, 3]), F @ K.CUP_SOCK, n + 1, xh, via=via)
                    G = [lk, cup, cap]; v = _clash(G + [sp], upstream) + _clash([sp], G)
                else:
                    Fp = A['F'][-1]
                    lk, pts = K.link_solid(Fp @ K.SPIG_SOCK, F @ K.CUP_SOCK, n - m + 1, Fp[:3, 0], via=via)
                    G = [lk, cup, cap]; jp = J[m - 1]
                    v = _clash([sp], upstream + G)
                    for qs in _samples(jp):
                        R_ = rot_line(jp['point'], jp['axis'], qs)
                        v += _clash([g.transform(R_[:3, :]) for g in G], upstream)
                    v += _rand_clash(J, m - 1, G, A['bodies_k'], rng_l)
                if m == n - 1:                         # the hand on the last joint
                    hl, _ = K.link_solid(F @ K.SPIG_SOCK, A['HF'] @ A['hsock'], 1, F[:3, 0], via=hvia)
                    H = [hl, hand_w]
                    for qs in _samples(j):
                        R_ = rot_line(p, a, qs)
                        v += _clash([g.transform(R_[:3, :]) for g in H], upstream + G + ([prev_spig] if prev_spig is not None else []))
                    v += _rand_clash(J, m, H, A['bodies_k'] + [union([prev_spig] + G)] if m else A['bodies_k'], rng_l)
                L_ = sum(np.linalg.norm(b_ - a_) for a_, b_ in zip(pts, pts[1:]))
                eg = env.get('root') if m == 0 else env.get(J[m - 1]['name'])
                out = _out(G, eg) + _out([sp], env.get(j['name']))
                sc_ = v * 1000.0 + out * 0.05 + L_ + abs(t) * 0.5
                if best is None or sc_ < best[0]: best = (sc_, v, t, th, F, G, sp, cup, out)
        
        sc_, v, t, th, F, G, sp, cup = best[:8]
        A['F'].append(F); A['layout'].append(dict(t=float(t), turn=float(np.degrees(th)), clash=float(v), outside_cm3=round(best[8] / 1000, 1)))
        if m == 0: st.extend(G); A['links']['station'] = G[0]
        else:
            bodies[(side, m - 1)] = union([prev_spig] + G); A['links'][m - 1] = G[0]
        if m == 0: upstream.extend(G)                  # station part: static
        else:
            upstream.append(bodies[(side, m - 1)])   # body m-1 is complete: upstream of the next joint
            A['bodies_k'].append(bodies[(side, m - 1)])
        prev_spig = sp
        print(f'  {side} {j["name"]:22s} slide {t:+5.0f} mm, turn {np.degrees(th):5.0f} deg, clash {v:7.1f} mm3, outside the follower {best[8] / 1000:5.1f} cm3', flush=True)
    F = A['F'][-1]
    hl, _ = K.link_solid(F @ K.SPIG_SOCK, A['HF'] @ A['hsock'], 1, F[:3, 0], via=adjust.get(J[-1]['name'], {}).get('hand_via', ()))
    bodies[(side, n - 1)] = union([prev_spig, hl, hand_w]); A['links'][n - 1] = hl


def pose_bodies(arms, bodies, q):
    out = {('station', -1): bodies[('station', -1)]}
    for side, A in arms.items():
        Tk = np.eye(4)
        for k, j in enumerate(A['J']):
            Tk = Tk @ rot_line(j['point'], j['axis'], q.get(j['name'], 0.0))
            out[(side, k)] = Tk
    return out


FOLLOWER = [None]


def checks(cfg, U, arms, bodies, N=400, seed=1):
    rng = np.random.default_rng(seed); rep = {}
    # 1. kinematics: the leader hand pose == the follower's (scaled) in random poses
    err = 0.0
    for _ in range(200):
        q = {j['name']: rng.uniform(j['lower'], j['upper']) for A in arms.values() for j in A['J']}
        P = pose_bodies(arms, bodies, q)
        for side, A in arms.items():
            k = len(A['J']) - 1
            lead = P[(side, k)] @ A['HF']
            h = cfg['arms'][side]['hand']
            fol = U.frame(cfg['root'], h['link'], q, cfg['scale'])
            R = np.eye(4); R[:3, :3] = C.rpy(*[math.radians(v) for v in h.get('rpy', (0, 0, 0))]); R[:3, 3] = h.get('xyz', (0, 0, 0))
            err = max(err, np.abs(lead - fol @ R).max())
    rep['kinematics_max_err'] = err
    # 2. clashes: random poses within the limits, every body pair (adjacent ones too), both arms + station
    keys = list(bodies)
    pairs = [(a, b) for i, a in enumerate(keys) for b in keys[i + 1:]]
    hits, worst, zero_hits, wq = 0, {}, [], {}
    bad_pairs = []
    last = {s_: len(A_['J']) - 1 for s_, A_ in arms.items()}
    bad_poses = []
    for t in range(N + 1):
        q = {} if t == 0 else {j['name']: rng.uniform(j['lower'], j['upper']) for A in arms.values() for j in A['J']}
        P = pose_bodies(arms, bodies, q)
        S = {k: (bodies[k] if k[0] == 'station' else bodies[k].transform(P[k][:3, :])) for k in keys}
        BB = {k: np.array(S[k].bounding_box()) for k in keys}
        hit = False; pp = []
        for a, b in pairs:
            A_, B_ = BB[a], BB[b]
            if (A_[:3] > B_[3:]).any() or (B_[:3] > A_[3:]).any(): continue
            v = (S[a] ^ S[b]).volume()
            if v > 5.0:
                hit = True; pp.append((a, b))
                if v > worst.get((a, b), 0): worst[(a, b)] = v; wq[(a, b)] = q
                if t == 0: zero_hits.append((a, b, round(v)))
        if t > 0 and hit: hits += 1; bad_poses.append(q); bad_pairs.append(pp)
    rep['clash_zero_pose'] = zero_hits
    rep['clash_poses'] = (hits, N)
    rep['clash_pairs'] = sorted(((f'{a[0]}{a[1]}', f'{b[0]}{b[1]}', round(v)) for (a, b), v in worst.items()), key=lambda x: -x[2])[:12]
    rep['_bad_poses'] = bad_poses
    rep['clash_worst_pose_deg'] = {f'{a[0]}{a[1]}-{b[0]}{b[1]}': {k: round(math.degrees(v)) for k, v in wq[(a, b)].items()
                                   if k in [jj['name'] for jj in arms.get(a[0], arms.get(b[0], {'J': []}))['J']] + ([jj['name'] for jj in arms[b[0]]['J']] if b[0] in arms else [])}
                                   for (a, b) in sorted(worst, key=lambda x: -worst[x])[:6]}
    # leader clashes in poses the FOLLOWER can reach (no self-collision there) are the ones that matter
    fo = FOLLOWER[0]
    only = []; only_arm = 0
    hand = lambda b: b[0] in last and b[1] == last[b[0]]
    for q, pp in zip(bad_poses, bad_pairs):
        if not fo.collides(q):
            only.append(q)
            # a pose counts as an ARM problem unless every clash is handle vs handle / the other arm / the station
            if any(not ((hand(a) and (hand(b) or b[0] != a[0])) or (hand(b) and (hand(a) or a[0] != b[0]))) for a, b in pp): only_arm += 1
    rep['clash_poses_follower_free'] = (len(only), N)
    rep['clash_poses_follower_free_not_handles'] = (only_arm, N)
    ins = {}
    for (side, k), b in bodies.items():
        e = fo.env.get('root' if side == 'station' else cfg['arms'][side]['joints'][k])
        if e is not None: ins[f'{side}{k}'] = round(100 * (1 - (b - e).volume() / b.volume()))
    rep['inside_follower_pct'] = ins
    rep['follower_hull_meshes'] = fo.hulls
    rep['_only'] = only
    # 3. masses, strength, holding torque
    masses = {k: v.volume() * 1e-9 * K.RHO * 1000 + (0 if k[0] == 'station' else HW_G) for k, v in bodies.items()}
    rep['arm_mass_g'] = {s: round(sum(m for k, m in masses.items() if k[0] == s)) for s in arms}
    ri = K.ch_r(6); w, h = K.BEAM_W, K.BEAM_H
    Ibox = min(h * w ** 3, w * h ** 3) / 12 - math.pi * ri ** 4 / 4
    S_beam = Ibox / (max(w, h) / 2)
    s_ = K.SOCK; S_plug = (s_ - 3.4) * s_ ** 2 / 6
    rep['section_modulus_mm3'] = dict(beam=round(S_beam), plug=round(S_plug))
    Smin = min(S_beam, S_plug)
    lever = {}; tau = {}
    for _ in range(300):
        q = {j['name']: rng.uniform(j['lower'], j['upper']) for A in arms.values() for j in A['J']}
        P = pose_bodies(arms, bodies, q)
        for side, A in arms.items():
            n = len(A['J'])
            tcp = (P[(side, n - 1)] @ A['HF'] @ np.array([0, 0, -146.0, 1]))[:3]
            for k in range(n):
                a0 = (P[(side, k)] @ np.r_[A['F'][k][:3, 3], 1])[:3]
                lever[(side, k)] = max(lever.get((side, k), 0), np.linalg.norm(tcp - a0))
                # gravity torque about joint k's axis from everything downstream
                p = (P[(side, k - 1)] if k else np.eye(4)) @ np.r_[A['J'][k]['point'], 1]
                ax = ((P[(side, k - 1)] if k else np.eye(4))[:3, :3] @ A['J'][k]['axis'])
                tq = 0.0
                for kk in range(k, n):
                    com = (P[(side, kk)] @ np.r_[np.array(bodies[(side, kk)].bounding_box()).reshape(2, 3).mean(0), 1])[:3]
                    tq += np.cross((com - p[:3]) / 1000, np.array([0, 0, -masses[(side, kk)] / 1000 * G])) @ ax
                tau[(side, k)] = max(tau.get((side, k), 0), abs(tq))
    rep['break_force_N'] = {f'{s}{k}': round(Smin * SIGMA / lever[(s, k)], 1) for (s, k) in lever}
    rep['hold_torque_Nm'] = {f'{s}{k}': round(tau[(s, k)], 3) for (s, k) in tau}
    return rep, masses


def main(path, N=400):
    cfg = json.load(open(path)); cfg['urdf'] = os.path.join(HERE, cfg['urdf']) if not os.path.isabs(cfg['urdf']) else cfg['urdf']; name = os.path.splitext(os.path.basename(path))[0]
    out = os.path.join(HERE, '..', '..', 'CAD', 'leader_kit', name); os.makedirs(out, exist_ok=True)
    t0 = time.time()
    U, arms, bodies, hand_print, fo = build(cfg); FOLLOWER[0] = fo
    print(f'{name}: built in {time.time() - t0:.0f} s')
    for side, A in arms.items():
        for j, F in zip(A['J'], A['F']):
            d = np.linalg.norm(np.cross(F[:3, 3] - j['point'], j['axis']))
            print(f"  {side} {j['name']:22s} module {((F[:3, 3] - j['point']) @ j['axis']):+6.1f} mm along the axis (off-line {d:.1e})")
    rep, masses = checks(cfg, U, arms, bodies, N)
    # print files: the standard module (same for every robot), the links of THIS robot, the station
    sd = os.path.join(out, 'print_ready_stl'); os.makedirs(sd, exist_ok=True)
    pr = []
    def save(rel, s):
        o, pb = on_bed(s); V, F_ = print_mesh(pb); p = os.path.join(sd, rel); os.makedirs(os.path.dirname(p), exist_ok=True); write_stl(p, V, F_)
        bb = pb.bounding_box()
        pr.append((rel, round(o), round(s.volume() / 1000, 1), pb.status().name == 'NoError', ' x '.join(f'{bb[i + 3] - bb[i]:.0f}' for i in range(3))))
    save('module/01_cup.stl', K.CUP); save('module/02_spigot.stl', K.SPIG); save('module/03_cap.stl', K.CAP)
    for side, A in arms.items():
        for k, lk in A['links'].items():
            save(f'links_{side}/{"00_station" if k == "station" else f"{k + 1:02d}_link"}.stl', lk)
    for k, v in hand_print.items(): save(f'gripper/{k}.stl', v)
    rep['print'] = pr
    # settings for the software: joint order + limits (the leader reads raw angles; its zero = the follower's zero)
    json.dump({s: [dict(name=j['name'], lower=j['lower'], upper=j['upper'],
                        module_side=int(np.sign(A['F'][i][:3, 2] @ j['axis']))) for i, j in enumerate(A['J'])]
               for s, A in arms.items()}, open(os.path.join(out, 'leader_settings.json'), 'w'), indent=1)
    rep_s = {k: v for k, v in rep.items() if not k.startswith('_')}
    json.dump(rep_s, open(os.path.join(out, 'report.json'), 'w'), indent=1, default=str)
    for k, v in rep_s.items():
        if k == 'print':
            for r in v: print(f'   print {r[0]:28s} {r[4]:>14s} mm  support {r[1]:5d} mm2  {r[2]:6.1f} cm3  watertight {r[3]}')
        else: print(f'  {k}: {v}')
    render(arms, bodies, os.path.join(out, 'preview.png'), cfg, name)
    print(f'{name}: done in {time.time() - t0:.0f} s')


def render(arms, bodies, path, cfg, name):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    poses = [('zero pose', {})]
    rng = np.random.default_rng(3)
    for A in arms.values(): pass
    q = {}
    for A in arms.values():
        for j in A['J']: q[j['name']] = 0.35 * rng.uniform(j['lower'], j['upper'])
    poses.append(('a pose', q))
    fig = plt.figure(figsize=(13, 6.5))
    for i, (ttl, q) in enumerate(poses):
        ax = fig.add_subplot(1, 2, i + 1, projection='3d')
        P = pose_bodies(arms, bodies, q)
        allv = []
        for k, b in bodies.items():
            s = b if k[0] == 'station' else b.transform(P[k][:3, :])
            V, F_ = mesh_arrays(s)
            tri = V[F_]
            n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
            sh = 0.35 + 0.65 * np.clip(n @ K._unit((0.4, -0.5, 0.75)), 0, 1)
            base = np.array((0.55, 0.68, 0.85)) if k[0] == 'station' else np.array((0.9, 0.9, 0.88))
            pc = Poly3DCollection(tri, facecolors=np.clip(base[None] * sh[:, None], 0, 1), linewidths=0)
            ax.add_collection3d(pc); allv.append(V)
        V = np.vstack(allv); c = (V.max(0) + V.min(0)) / 2; r = (V.max(0) - V.min(0)).max() / 2
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.view_init(18, -35); ax.set_axis_off(); ax.set_title(ttl)
    fig.suptitle(f'universal leader kit: {name} (standard joint modules + generated links), scale {cfg["scale"]}')
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


if __name__ == '__main__':
    main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 400)
