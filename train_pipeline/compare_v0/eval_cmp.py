"""Policy comparison on scene_v0 (2026-12-04): one approach, N trials, the SAME trials for every approach (seeded), scored.

    conda activate env_isaaclab           # run from the repo root
    OMNI_KIT_ACCEPT_EULA=YES python train_pipeline/compare_v0/eval_cmp.py --name act_full --mode full \\
        --server "lerobot_env:train_pipeline/compare_v0/lerobot_server.py --checkpoint <.../pretrained_model>"
    ... --mode ik          perception (OWLv2 + depth) + IK + the planner bring the open hand to the ready pose in front of
                           the shelf; the policy takes over there (the handover the demos mark as handover_frame)
    ... --mode full        the policy does everything from the folded arm (where the demos start)
    ... --mode planner     no policy: perception + IK + the planner do the whole pick (the reference); --find truth = the
                           simulator's true product position instead of the camera
    ... --trials 30 --seed 1000

Every trial: the products put back, the robot folded at home, then the trial's own randomisation (seed + trial index):
the milk +-3 cm / +-15 deg, domain randomisation (record/domain_rand.py: lights, floor, camera tilt, the other products).
The demos used seed 1 (record_sim.py): other seeds = positions and scenes the policies never saw.
Scored (results.json + one line per trial): grasped (product up > 15 mm), lifted out (up > 15 mm AND pulled > 50 mm
toward the robot with the product within 30 deg of upright, held for 1 s: the trial ends there = success), knocked (another product moved > 10 mm), dropped,
time. Contact sheets (scene / wrist camera every 2 s) per trial in --out.

Server: "<conda env>:<script> <args>"; the server speaks eval/policy_server.py's protocol, with more in each request:
    {'state': [7], 'images': {key: (H, W, rgb bytes)}, 'depth': (H, W, uint16 mm bytes), 'cam_pose': [16], 'K': [9],
     'base0': [3], 'task': str, 'reset': bool}  ->  {'action': [7]}
"""
import argparse, json, math, os, pickle, random, shlex, socket, struct, subprocess, sys, threading, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..')); sys.path.insert(0, os.path.join(HERE, '..', 'record'))
import common as C                                                       # noqa: E402
sys.path.insert(0, str(C.REPO / 'scripts' / 'common')); import repo_paths as RP   # noqa: E402,F401

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--name', required=True, help='results go to outputs/compare_v0/eval/<name>/')
ap.add_argument('--mode', choices=('full', 'ik', 'planner'), required=True)
ap.add_argument('--server', default=None, help='"<conda env>:<script> <args>" (not for --mode planner)')
ap.add_argument('--find', choices=('camera', 'truth'), default='camera', help='ik / planner: where the product is taken from')
ap.add_argument('--trials', type=int, default=30)
ap.add_argument('--first', type=int, default=0, help='start at this trial index (resume)')
ap.add_argument('--seed', type=int, default=1000)
ap.add_argument('--product_xy', type=float, default=0.03)
ap.add_argument('--product_yaw', type=float, default=15.0)
ap.add_argument('--base_xy', type=float, default=0.0, help='m: the robot put up to this far from its normal spot (x and y)')
ap.add_argument('--base_yaw', type=float, default=0.0, help='deg: and turned up to this much')
ap.add_argument('--depth_noise', action='store_true', help='real-camera depth noise (depth_noise.py) on the depth the POLICY '
                'gets (the planner / IK camera finder keeps the clean depth)')
ap.add_argument('--layout', default='compare', help="shelf_v0 product layout ('compare_clutter': a product each side "
                'of the milk on its board)')
ap.add_argument('--cam_err', default=None, help='"M,DEG": scene camera pose error the POLICY gets (hand-eye calibration '
                'error): per trial up to M metres and DEG degrees on each axis, in the camera frame')
ap.add_argument('--push', default=None, help='"M,S": at S s of policy time move the milk M along the board (+-, kept within '
                '+-4 cm of its spot) and up to M / 2 in / out, +-10 deg, if nothing has touched it yet')
ap.add_argument('--latency', type=int, default=0, help='apply each action this many control steps (1/30 s) late')
ap.add_argument('--joint_offset', default=None, help='"DEG,MM": per-trial joint calibration error: arm joints up to DEG, '
                'lift up to MM (the policy reads state + e and its commands land at action - e)')
ap.add_argument('--tilt', type=float, default=40.0)
ap.add_argument('--max_s', type=float, default=None, help='policy time limit (default 30 s full, 25 s ik)')
ap.add_argument('--port', type=int, default=9990)
ap.add_argument('--window', action='store_true')
args = ap.parse_args()
MAX_S = args.max_s or (30.0 if args.mode == 'full' else 25.0)
OUT = C.OUTPUTS_DIR / 'compare_v0' / 'eval' / args.name
OUT.mkdir(parents=True, exist_ok=True)

server = sock = None
if args.mode != 'planner':
    env, rest = args.server.split(':', 1)
    cmd = ['conda', 'run', '--no-capture-output', '-n', env, 'python'] + shlex.split(rest) + ['--port', str(args.port)]
    server = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, cwd=str(C.REPO))
    for line in server.stdout:
        print('  [server]', line.rstrip(), flush=True)
        if line.startswith('READY'):
            break
    else:
        sys.exit('the policy server did not start')
    threading.Thread(target=lambda: [print('  [server]', l.rstrip(), flush=True) for l in server.stdout], daemon=True).start()

import scene_robot as R                                                  # noqa: E402
import shelf_v0 as V0                                                    # noqa: E402
V0.use_layout(args.layout)
st = V0.stations()
SID = 'shelf_b1_milk_b01'
S0 = dict(st[SID])
app = R.start_app(not args.window)
import numpy as np                                                       # noqa: E402
from PIL import Image, ImageDraw                                          # noqa: E402
os.environ.setdefault('MM_WRIST_CAM', 'ov2710')     # every compare_v0 model was trained with the OV2710 fisheye
import cameras as CAM                                                    # noqa: E402
import pick_place_mono as PP                                             # noqa: E402
import sim_common as SCM                                                 # noqa: E402
import perception_v0 as PV                                               # noqa: E402
import grasp_plan_mono as G                                              # noqa: E402
import domain_rand as DR                                                 # noqa: E402
import depth_noise as DN                                                 # noqa: E402

task, items, watch = R.load(app, not args.window, fill=0.0, build=V0.build, home=V0.HOME_RAD)
PP.init(task, items, watch, st, tilt=args.tilt, headless=not args.window, out=None, scene=V0, fixed=True,
        lift_out=args.mode != 'full')
PP.ROBOT['at'] = 'home'
SCM.bind(task, items, PP)
DRS = DR.DomainRand(task, items, PP)
K_SCENE = PV.intrinsics()


def wrist_rgbd(fr):
    """Wrist depth + its camera pose / K for the request (Gemini 305 wrist only; {} with the OV2710). The pose is the
    sim's true one: on the real robot it comes from the measured joints (so the realrobot joint error would also shift it)."""
    d = fr.get('left_wrist_depth')
    if d is None:
        return {}
    w_mm = np.clip(d * 1000, 0, 65535).astype(np.uint16)
    if args.depth_noise:
        w_mm = DN.apply_g305(w_mm, EP['wnoise'], EP['wnrng'], fr['left_wrist_rgb'])
    return {'wrist_depth': (*w_mm.shape, w_mm.tobytes()),
            'wrist_cam_pose': [float(x) for x in CAM.pose(task.cams['left_wrist']).reshape(-1)],
            'wrist_K': [float(x) for x in CAM.intrinsics(CAM.WRIST).reshape(-1)]}
EVERY = round(60 / C.FPS)

if server is not None:
    sock = socket.create_connection(('127.0.0.1', args.port))


def ask(obs):
    data = pickle.dumps(obs, protocol=4)
    sock.sendall(struct.pack('>I', len(data)) + data)
    head = b''
    while len(head) < 4:
        head += sock.recv(4 - len(head))
    n = struct.unpack('>I', head)[0]; buf = b''
    while len(buf) < n:
        buf += sock.recv(n - len(buf))
    return np.asarray(pickle.loads(buf)['action'], np.float32)


class Handover(Exception):
    pass


EP = {}


def _chosen(sid, name):
    SCM.jitter_product(name, *EP['product'])
    DRS.others(name, EP['rng'])


def _start(sid, name):
    for _ in range(12):
        task.world.render()
    if args.mode == 'full':
        raise Handover(name)


def _approach(sid, name, **kw):
    if args.mode == 'ik':
        raise Handover(name)


PP.HOOKS.update(pick_chosen=_chosen, pick_start=_start, approach=_approach)
DET = None
if args.mode in ('ik', 'planner') and args.find == 'camera':
    DET = PV.Detector()

    def _locate(sid, name):
        S = st[sid]
        if os.environ.get('EVAL_DEBUG'):
            from isaacsim.core.prims import SingleXFormPrim
            for n_, bs in PP.MOVABLE.items():
                p_, q_ = bs[0].get_world_pose(); p0_ = PP.START[n_][0][0]
                w_, x_, y_, z_ = q_
                print(f'      DEBUG {n_}: moved {np.linalg.norm(np.asarray(p_) - p0_) * 1000:.0f} mm, z {p_[2]:.3f}, '
                      f'tilt {math.degrees(math.acos(max(-1, min(1, 1 - 2 * (x_ * x_ + y_ * y_))))):.0f} deg', flush=True)
            print(f'      DEBUG joints {np.round(SCM.state(), 3)}', flush=True)
        r = PV.locate_for(task, task.cams, DET, S, int(S['board'][-1]), V0.short(S['product']), G.dims(S['product']))
        if os.environ.get('EVAL_DEBUG'):
            q_ = task.robot.get_joint_positions(); il, ip = task.idx['lift'], task.idx['scene_camera_pitch']
            print(f'      DEBUG look: lift {q_[il]:.3f} (goal {task.q_goal[il]:.3f}, cmd {task.q_cmd[il]:.3f}), pitch '
                  f'{math.degrees(q_[ip]):.1f} deg (goal {math.degrees(task.q_goal[ip]):.1f}, cmd {math.degrees(task.q_cmd[ip]):.1f}), '
                  f't {task.t:.1f}', flush=True)
        task.q_goal[task.idx['scene_camera_pitch']] = math.radians(EP['tilt'])     # back to the trial's tilt (as the demos)
        if r is not None:
            EP['seen_err_mm'] = float(np.linalg.norm(np.asarray(r['xy']) - R.positions(PP.watch)[name][:2]) * 1000)
        return None if r is None else r['xy']
    PP.HOOKS['locate'] = _locate

prod_name = PP.NAMES.get(items['processed_milk_b01']['pkg'], 'milk')
TEXT = C.lift_out_text(prod_name)


TILT_MAX = 30.0                 # a lift counts only with the product within 30 deg of upright (not lying across the jaws)


def held_state(name, p0b):
    pb = task.to_base(R.positions({name: PP.watch[name]})[name])
    return pb[2] - p0b[2], p0b[0] - pb[0], pb


def tilt_deg(name):
    """Angle between the product's up axis and the world's (an upright product: ~0)."""
    from isaacsim.core.prims import SingleXFormPrim
    w, x, y, z = SingleXFormPrim(PP.watch[name]).get_world_pose()[1]
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


results = []
prev = OUT / 'results.json'
if args.first and prev.exists():
    results = [r for r in json.load(open(prev))['trials'] if r['trial'] < args.first]
for trial in range(args.first, args.trials):
    rng = random.Random(args.seed * 1000 + trial)
    EP.clear()
    EP['rng'] = rng
    EP['product'] = (rng.uniform(-args.product_xy, args.product_xy), rng.uniform(-args.product_xy, args.product_xy),
                     math.radians(rng.uniform(-args.product_yaw, args.product_yaw)))
    dr = DRS.episode(rng, args.tilt); EP['tilt'] = dr['dr_camera_tilt_deg']
    # robot spot: drawn AFTER the product / DR draws, so the milk placements stay those of the base-0 tests
    bx, by, byaw = ((rng.uniform(-args.base_xy, args.base_xy), rng.uniform(-args.base_xy, args.base_xy),
                     rng.uniform(-args.base_yaw, args.base_yaw)) if (args.base_xy or args.base_yaw) else (0.0, 0.0, 0.0))
    if args.depth_noise:                              # drawn last: the milk / robot spots stay those of the clean tests
        EP['nrng'] = np.random.default_rng([args.seed, trial]); EP['noise'] = DN.episode_params(EP['nrng'])
        # wrist RGB-D (Gemini 305, MM_WRIST_CAM=g305): its own generator, the scene-camera noise stays the same
        EP['wnrng'] = np.random.default_rng([args.seed, trial, 1]); EP['wnoise'] = DN.episode_params_g305(EP['wnrng'])
    # robustness draws (rigorous tests, 2026-12-10): their own generator, so the milk / robot / noise draws stay the same
    prng = np.random.default_rng([args.seed, trial, 99])
    E_CAM = np.eye(4); E_Q = np.zeros(7)
    if args.cam_err:
        m_, d_ = (float(v) for v in args.cam_err.split(','))
        ax = np.radians(prng.uniform(-d_, d_, 3)); cx_, sx_ = np.cos(ax), np.sin(ax)
        Rx = np.array([[1, 0, 0], [0, cx_[0], -sx_[0]], [0, sx_[0], cx_[0]]])
        Ry = np.array([[cx_[1], 0, sx_[1]], [0, 1, 0], [-sx_[1], 0, cx_[1]]])
        Rz = np.array([[cx_[2], -sx_[2], 0], [sx_[2], cx_[2], 0], [0, 0, 1]])
        E_CAM[:3, :3] = Rz @ Ry @ Rx; E_CAM[:3, 3] = prng.uniform(-m_, m_, 3)
    if args.joint_offset:
        d_, mm_ = (float(v) for v in args.joint_offset.split(','))
        E_Q[0] = prng.uniform(-mm_, mm_) / 1000.0; E_Q[1:6] = np.radians(prng.uniform(-d_, d_, 5))
    PUSH = None
    if args.push:
        m_, t_ = (float(v) for v in args.push.split(','))
        px = float(np.clip(EP['product'][0] + prng.choice([-1, 1]) * m_, -0.04, 0.04)) - EP['product'][0]
        PUSH = dict(t=t_, dx=px, dy=float(prng.uniform(-m_ / 2, m_ / 2)), dyaw=math.radians(prng.uniform(-10, 10)))
    task.home = (V0.HOME_RAD[0] + bx, V0.HOME_RAD[1] + by, V0.HOME_RAD[2] + math.radians(byaw))
    st[SID].update(x=S0['x'] + bx, y=S0['y'] + by, yaw=S0['yaw'] + byaw)
    PP.reset_robot()
    PP.restore()
    name = None; t_wall = time.time(); res = dict(trial=trial, product_jitter=[EP['product'][0], EP['product'][1],
                                                                             math.degrees(EP['product'][2])],
                                                   base_jitter=[bx, by, byaw])
    if args.cam_err:
        res['cam_err'] = [float(x) for x in E_CAM[:3, 3]] + [float(math.degrees(math.acos(max(-1, min(1, (np.trace(E_CAM[:3, :3]) - 1) / 2)))))]
    if args.joint_offset:
        res['joint_offset'] = [float(E_Q[0] * 1000)] + [float(math.degrees(x)) for x in E_Q[1:6]]
    n0 = len(task.results)
    try:
        if args.mode == 'planner':
            ok, why = PP.run(SID)
            res.update(success=bool(ok), why=why)
            r_ = [r for r in task.results[n0:] if r[0] == 'lifted out']
            res['grasped'] = bool(r_ and r_[-1][1])
        else:
            PP.run(SID)                                   # raises Handover through run()? no: run() catches RuntimeError only
            res.update(success=False, why='the planner finished without handing over')
    except Handover as h:
        name = h.args[0]
    if 'seen_err_mm' in EP:
        res['seen_err_mm'] = EP['seen_err_mm']
    if name is None and args.mode != 'planner':
        r_ = [r for r in task.results[n0:] if not r[1]]
        res.update(success=False, grasped=False, why='no handover: ' + (r_[0][2] if r_ else 'planner failed'))
    if name is not None:                                  # ---- the policy in control
        wt = dict(PP.watch); p0 = R.positions(wt); p0b = task.to_base(p0[name])
        t0 = task.t; k = 0; rise_max = 0.0; ok_since = None; sheet = []
        b0 = task.base_pose(); base0 = [float(b0[0][0]), float(b0[0][1]), float(b0[1])]
        import collections
        queue = collections.deque()
        while task.t - t0 < MAX_S:
            fr = CAM.capture(task, task.cams)
            d_mm = np.clip(fr['scene_depth'] * 1000, 0, 65535).astype(np.uint16)
            if args.depth_noise:
                d_mm = DN.apply(d_mm, EP['noise'], EP['nrng'], fr['scene_rgb'])
            imgs = {key: (*fr[f'{cam}_rgb'].shape[:2], fr[f'{cam}_rgb'].tobytes()) for key, cam in C.CAMERAS.items()}
            q_now = SCM.state()
            a = ask({'state': [float(x) for x in q_now + E_Q], 'images': imgs, 'depth': (*d_mm.shape, d_mm.tobytes()),
                     'cam_pose': [float(x) for x in (PV.camera_pose(task.cams) @ E_CAM).reshape(-1)],
                     'K': [float(x) for x in K_SCENE.reshape(-1)], 'base0': base0, 'task': TEXT, 'reset': k == 0,
                     **wrist_rgbd(fr)})
            a = a - E_Q                                   # a joint offset: the command lands e away from what it meant
            if args.latency:
                if not queue:
                    queue.extend([np.asarray(q_now, np.float32)] * args.latency)    # hold still until the first action lands
                queue.append(a); a = queue.popleft()
            SCM.command(a)
            if PUSH is not None and task.t - t0 >= PUSH['t']:
                untouched = np.linalg.norm(task.to_base(R.positions({name: PP.watch[name]})[name]) - p0b) < 0.003
                res['pushed'] = bool(untouched)
                if untouched:
                    # jitter_product turns about the RESTING centre r: shift so the turn is about the milk's own centre c
                    _, rx_, ry_, _ = items[name]['rest']; cw_ = R.positions({name: PP.watch[name]})[name]
                    cc_, ss_ = math.cos(PUSH['dyaw']), math.sin(PUSH['dyaw']); ux_, uy_ = cw_[0] - rx_, cw_[1] - ry_
                    SCM.jitter_product(name, PUSH['dx'] + ux_ - (cc_ * ux_ - ss_ * uy_),
                                       PUSH['dy'] + uy_ - (ss_ * ux_ + cc_ * uy_), PUSH['dyaw'])
                    for _ in range(2):
                        task.step_once()
                    p0b = task.to_base(R.positions({name: PP.watch[name]})[name])
                    res['push'] = [PUSH['dx'], PUSH['dy'], math.degrees(PUSH['dyaw'])]
                PUSH = None
            for _ in range(EVERY):
                task.step_once()
            if k % (2 * C.FPS) == 0:
                sheet.append((task.t - t0, fr['scene_rgb'], fr['left_wrist_rgb']))
            k += 1
            up, out, _ = held_state(name, p0b); rise_max = max(rise_max, up)
            good = up > 0.015 and out > 0.05 and tilt_deg(name) < TILT_MAX
            ok_since = (ok_since if ok_since is not None else task.t) if good else None
            if ok_since is not None and task.t - ok_since >= 1.0:
                break
        up, out, pb = held_state(name, p0b)
        moved = {n: d for n, d in R.knocked(wt, p0).items() if n != name}
        tilt = tilt_deg(name)
        # a milk knocked onto its side reads ~37 mm "up" (its origin is at the bottom face): not a grasp
        res.update(success=bool(ok_since is not None and task.t - ok_since >= 1.0 and not moved),
                   grasped=bool(rise_max > 0.015 and tilt < 45), lifted_mm=up * 1000, out_mm=out * 1000,
                   rise_max_mm=rise_max * 1000, knocked=sorted(moved), policy_s=task.t - t0, tilt_deg=tilt,
                   dropped=bool(rise_max > 0.015 and up < 0.005), why='')
        W = 256; cols = sheet[:15]
        im = Image.new('RGB', (W * max(1, len(cols)), 30 + 144 + 144 + 4), (255, 255, 255)); dd = ImageDraw.Draw(im)
        dd.text((6, 8), f'{args.name} trial {trial}: {"SUCCESS" if res["success"] else "fail"}  max rise {rise_max*1000:.0f} mm, '
                        f'end up {up*1000:.0f} / out {out*1000:.0f} mm  {res["policy_s"]:.0f} s', fill=(0, 0, 0))
        for i, (t, sc, wr) in enumerate(cols):
            im.paste(Image.fromarray(sc).resize((W, 144)), (W * i, 30)); im.paste(Image.fromarray(wr).resize((W, 144)), (W * i, 176))
            dd.text((W * i + 4, 32), f'{t:.0f} s', fill=(255, 255, 0))
        im.save(OUT / f'trial_{trial:02d}.jpg', quality=80)
    res['wall_s'] = time.time() - t_wall
    results.append(res)
    print(f'=== {args.name} trial {trial}: {"SUCCESS" if res.get("success") else "fail"}  ' +
          ', '.join(f'{k} {v:.0f}' if isinstance(v, float) else f'{k} {v}' for k, v in res.items()
                    if k not in ('trial', 'product_jitter', 'success')), flush=True)
    n = len(results)
    summ = dict(name=args.name, mode=args.mode, find=args.find, server=args.server, trials=n, base_xy=args.base_xy, base_yaw=args.base_yaw,
                depth_noise=args.depth_noise,
                success=sum(bool(r.get('success')) for r in results), grasped=sum(bool(r.get('grasped')) for r in results))
    json.dump(dict(summary=summ, trials=results), open(OUT / 'results.json', 'w'), indent=1)

n = len(results)
print(f'\n{args.name}: success {sum(bool(r.get("success")) for r in results)}/{n}, grasped '
      f'{sum(bool(r.get("grasped")) for r in results)}/{n}  -> {OUT}', flush=True)
if sock:
    sock.close()
if server:
    server.wait(timeout=30)
PP.close()
app.close()
