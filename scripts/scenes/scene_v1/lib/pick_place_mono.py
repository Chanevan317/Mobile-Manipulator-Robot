"""Pick a store product into the robot's tote and put it back: the planner-driven pick / place of pick_to_tote_mono.py,
importable (2026-11-19) so the station panel and the LeRobot recorder (train_pipeline/record) share one copy.

    import pick_place_mono as PP
    PP.init(task, items, watch, st, tilt=40, headless=True, out=None)   # after scene_robot.load(); builds the planner
    ok, why = PP.run(sid)            # put moved products back, drive to station sid, pick into the tote, fold
    ok, why = PP.run_place()         # the last picked product from the tote back to its spot
    PP.restore(); PP.reset_robot(); PP.close()

Moves are checked offline (collide.py: furniture, products, the robot, the carried product); plans are cached in
~/.cache/mobile_manipulator/pick_to_tote_plans.json. See pick_to_tote_mono.py and CLAUDE.md item 29 for the lessons.
"""
import json, math, os, time
import numpy as np
import cameras as CAM
import grasp_plan_mono as G
import mono_poses as MP
import scene_robot as R
import scara_ik as K
import collide as CO
import scene as SC
import assets as SA
import smooth_path as SP

P = math.pi / 2
READY_GAP = 0.12        # m: the hand this far in front of the furniture while the arm unfolds / folds
STOW_LEFT = {**MP.STOW, 'shoulder_pan': -MP.STOW['shoulder_pan'], 'elbow_pan': -MP.STOW['elbow_pan'],
             'wrist_pan': -MP.STOW['wrist_pan']}   # ring robot: the travel fold mirrored, clear at lift 0 .. 0.81 (offline check)
if MP.LAYOUT in ('prototype_mono_arm', 'prototype_mono_easymech'):     # mono holder: the shoulder's +-115 never wraps past the back, one fold for every grasp
    STOW_LEFT = MP.STOW
PLAN_SPEED = 0.8        # planned (waypoint) moves run at this fraction of the joint speeds (0.4 until 2026-12-03: the
                        # ring robot's geared ring lagged at full speed; the holder robot's shoulder is a plain STS3215)
CARRY_SPEED = 0.6       # the place-back swing to the shelf (waypoint plans; 2026-12-03: at 0.8 it knocked the cracker's
                        # neighbour 28 mm, yogurt_c01's 14 mm; 0.4 had passed). The swing into the tote stays at PLAN_SPEED
BLEND = os.environ.get('P2T_BLEND', '1') != '0'   # the moves between two jaw actions as ONE trajectory (smooth_path.Blender,
                                                  # 2026-12-03); P2T_BLEND=0 = the old move-settle-move
PAUSE = 0.4             # fixed pauses (before a pick, after releasing, before checking where the product ended) x this
SETTLE_CAP = 1.0        # s: the longest a move waits for the arm to stop (it hunted for up to 8 s holding a product)
# furniture boxes grow by this on every side in the offline collision checks (5 mm). P2T_FURN_MARGIN (m) overrides it
# (2026-12-08: the EasyMech cereal place back hit the detailed rack in Isaac on a route the 5 mm boxes called clear)
FURN_MARGIN = float(os.environ.get('P2T_FURN_MARGIN', 0.005))
CACHE_FILE = os.path.join(os.path.expanduser('~'), '.cache', 'mobile_manipulator',
                          ('pick_to_tote_plans.json' if MP.LAYOUT == 'prototype_mono_arm' else f'pick_to_tote_plans_{MP.LAYOUT}.json')
                          .replace('.json', '.json' if FURN_MARGIN == 0.005 else f'_m{FURN_MARGIN * 1000:.0f}.json'))   # own cache per margin
if CO.KO.zones(MP.LAYOUT):    # forbidden zones (keepout.py): plans made without / with other zones must not be reused
    import hashlib
    CACHE_FILE = CACHE_FILE.replace('.json', '_ko' + hashlib.md5(repr((CO.KO.boxes(MP.LAYOUT))).encode()).hexdigest()[:8] + '.json')

# set by init()
task = items = watch = st = cams = planner = chk = BL = None
CACHE = {}
OPT = dict(tilt=40.0, headless=False, out=None, scene_cam=CAM.SCENE_MODEL, scene=None, fixed=False, lift_out=False)
shots = []
MOVABLE, START = {}, {}
ROBOT = {'at': 'home', 'stow': MP.STOW}       # where the robot is parked and which travel fold it has
CTX = {}                                      # the last pick, while its product is in the tote: {'place': fn, 'sid', 'name'}
# recording hooks (train_pipeline/record): HOOKS[event](sid=..., name=...) for 'pick_chosen' (product chosen, before
# driving), 'pick_start' (parked at the station), 'pick_end' (folded, reports done), 'place_start', 'place_end';
# 'locate'(sid, name) -> world (x, y) of the product from perception (scene_v0), replacing the simulator's position;
# 'approach'(sid, name, ready, grasp, out, elbow, jopen) when the arm stops at the ready pose (lift_out mode only: the
# IK -> policy handover of the policy comparison, train_pipeline/compare_v0)
HOOKS = {}


def _hook(event, **kw):
    fn = HOOKS.get(event)
    if fn:
        fn(**kw)


def init(task_, items_, watch_, st_, tilt=40.0, headless=False, out=None, workers=None, scene=None, fixed=False, lift_out=False):
    """Bind to a loaded scene (scene_robot.load) and start the planner. out: folder for headless camera shots (None = off).
    scene: the scene module whose furniture_boxes() the planner avoids (default scene_v1's `scene`); fixed: the base
    never drives (scene_v0: one shelf, every station has the same base pose): no legs, no re-stationing."""
    global task, items, watch, st, cams, planner, chk, BL, CACHE, MOVABLE, START
    task, items, watch, st = task_, items_, dict(watch_), st_
    cams = task.cams
    OPT.update(tilt=tilt, headless=headless, out=out, scene_cam=CAM.SCENE_MODEL, scene=scene, fixed=fixed, lift_out=lift_out)
    if out:
        os.makedirs(out, exist_ok=True)
    planner = CO.Planner(MP.LAYOUT, workers) if workers else CO.Planner(MP.LAYOUT)
    chk = planner.chk
    BL = SP.Blender(task, chk, on=BLEND, log=lambda m: print(m, flush=True))
    try:
        CACHE = json.load(open(CACHE_FILE))
    except Exception:
        CACHE = {}
    task.q_goal[task.idx['scene_camera_pitch']] = math.radians(tilt)
    task.profile = 'trap'        # as the mono shelf task: trapezoid moves (full allowed speed after a 0.3 s ramp)
    task.settle_mode = 'still'   # a move is done once the joints stop (holding a product the wrist pitch sags)
    task.settle_cap = SETTLE_CAP
    task.jaw_mode = 'stop'       # jaw actions end when the jaws stop (on the product or at the target)
    if os.environ.get('P2T_DEBUG'):  # after every move: commanded vs measured joints, TCP, jaw gap              # after every move: commanded vs measured joints, TCP, jaw gap
        def _wrap(fn, name_):
            def w(*a_, **k_):
                r = fn(*a_, **k_)
                q = task.robot.get_joint_positions(); g = task.q_goal
                err = {k: round(math.degrees(q[task.idx[f'left_{k}']] - g[task.idx[f'left_{k}']]), 1) for k in ('shoulder_pan', 'elbow_pan', 'wrist_pan', 'wrist_pitch')}
                err['lift_mm'] = round((q[task.idx['lift']] - g[task.idx['lift']]) * 1000, 1)
                t = task.to_base(task.tcp['left'].get_world_pose()[0])
                gap = (q[task.idx['left_finger_right']] + q[task.idx['left_finger_left']]) * 1000
                print(f'      [debug] {name_:10s} TCP ({t[0]:+.3f}, {t[1]:+.3f}, {t[2]:.3f}) jaw gap {gap:5.1f}  errors deg {err}', flush=True)
                return r
            return w
        task.joint_move = _wrap(task.joint_move, 'joint_move'); task.cart_move = _wrap(task.cart_move, 'cart_move')
        task.jaw = _wrap(task.jaw, 'jaw')
    from isaacsim.core.prims import SingleXFormPrim
    MOVABLE = {n: [SingleXFormPrim(b_) for b_ in it['bodies']] for n, it in items.items()
               if it['role'] in ('product', 'filler') and it.get('bodies') and (it['role'] == 'product' or it.get('dynamic'))}
    START = {n: [tuple(np.array(v, float) for v in b_.get_world_pose()) for b_ in bs] for n, bs in MOVABLE.items()}


def close():
    if planner is not None:
        planner.close()


def shot(label):
    """Headless: the two views side by side -> <out>/<station>_<k>_<label>.png."""
    if not OPT['headless'] or not OPT['out'] or not cams:
        return
    from PIL import Image, ImageDraw
    fr = CAM.capture(task, cams)
    a, b = fr['scene_rgb'], fr['left_wrist_rgb']
    im = Image.new('RGB', (a.shape[1] + b.shape[1] + 10, max(a.shape[0], b.shape[0]) + 30), (255, 255, 255))
    im.paste(Image.fromarray(a), (0, 30)); im.paste(Image.fromarray(b), (a.shape[1] + 10, 30))
    d = ImageDraw.Draw(im)
    d.text((8, 8), f'scene camera ({OPT["scene_cam"]}, tilt {OPT["tilt"]:.0f} deg): {label}', fill=(0, 0, 0))
    d.text((a.shape[1] + 18, 8), 'wrist camera', fill=(0, 0, 0))
    p = os.path.join(OPT['out'], f'{ROBOT["at"]}_{len(shots):02d}_{label.replace(" ", "_")}.png'); im.save(p); shots.append(p)


def product_for(sid):
    """(name, {name: body path} of every candidate) of the product station sid picks: the nearest movable product of
    that kind to the station's target, a task product or a filler with physics (the scene has one task product per
    package; e.g. the yogurt task product is on the table, the dairy board's yogurts are fillers)."""
    S = st[sid]
    pkg = S['product']
    cand = {n: it['bodies'][0] for n, it in items.items() if it.get('pkg') == pkg and it['role'] in ('product', 'filler')
            and it.get('bodies') and (it['role'] == 'product' or it.get('dynamic'))}
    if not cand:
        raise RuntimeError(f'no movable product {pkg} in the scene')
    pos0 = R.positions(cand)
    tgt = np.array(S['target'][:2])
    name = min(cand, key=lambda n: (items[n]['role'] != 'product' or np.linalg.norm(pos0[n][:2] - tgt) > 0.3,
                                     np.linalg.norm(pos0[n][:2] - tgt)))      # the task product if it is there, else the nearest
    return name, cand


SHIFT = {}           # sid -> (dx, dy) world: the base stood this far from the station for its product (restation)


def restation(sid, name):
    """Move the base along the floor so the product sits where the station planned it (station reach / offset in the
    base frame). The station is computed from where the scene SHOULD put the product; one that rests elsewhere (the
    chocolate lying flat rests 83 mm nearer than planned, an old scene placement bug) made the arm fold too tight after
    the shoulder moved forward (2026-11-24). Only when the move is > 20 mm and the robot's outline stays clear."""
    import stations_mono as ST
    S = st[sid]
    bp, byaw = task.base_pose()
    c = task.to_base(R.positions({name: watch[name]})[name])[:2]
    ex, ey = c[0] - S['reach'], c[1] - S.get('offset', 0.0)
    if math.hypot(ex, ey) < 0.02:
        return
    gx, gy = bp[0] + math.cos(byaw) * ex - math.sin(byaw) * ey, bp[1] + math.sin(byaw) * ex + math.cos(byaw) * ey
    if ST.hits(ST.footprint(gx, gy, S['yaw'])):
        task.report('re-stationed', f'the product is {ex * 1000:+.0f} / {ey * 1000:+.0f} mm from the plan, but the base '
                    'cannot move there (outline not clear): picking from the station')
        return
    task.drive_to(np.array([gx, gy, math.radians(S['yaw'])]), f'{sid} (moved to the product)')
    SHIFT[sid] = (gx - S['x'], gy - S['y'])
    task.report('re-stationed', f'the product is {ex * 1000:+.0f} / {ey * 1000:+.0f} mm (forward / left) from where the '
                'station planned it: the base moved by that much')


# ---------------------------------------------------------------- one pick
def pick(sid):
    """Drive to station sid, pick its product, put it in the tote, fold. Raises RuntimeError when it can't."""
    S = st[sid]
    global watch
    pkg = S['product']
    name, cand = product_for(sid)
    if items[name]['role'] != 'product':
        print(f'NOTE: {name} is a filler in a packed run (facings ~6 mm apart); the open jaws need ~15 mm beside the product, '
              f'so the grasp may fail. The scene leaves 50 mm gaps only around the task products (scene.TASK_GAP).', flush=True)
    watch = {**watch, name: cand[name]}
    BL.steps = []                                 # nothing left queued from a pick that failed half-way
    _hook('pick_chosen', sid=sid, name=name)
    narrow, deep, h = G.dims(pkg)
    print(f"\nPick to tote: {name} ({pkg}), {narrow*1000:.0f} x {deep*1000:.0f} x {h*1000:.0f} mm, {S['grasp']} grasp, "
          f"scene camera {OPT['scene_cam']} at {OPT['tilt']:.0f} deg\n", flush=True)

    if True:
        task.wait(0.5 * PAUSE)
        # which side the arm will reach round: the grasp's ring angle, predicted from the product's resting spot and the
        # station's base pose. The ring can't wrap past +-180 deg, so going from the right-hand travel fold (ring -80) to a
        # grasp with the ring on the left turns it through the front, past the furniture (it hit the grey shelf's front post).
        # Such grasps use the MIRRORED fold (ring +80), taken at home in open space before driving.
        zb_, rx, ry, _ = items[name]['rest']; sy_ = math.radians(S['yaw'])
        dx, dy = rx - S['x'], ry - S['y']
        c_pred = (math.cos(sy_) * dx + math.sin(sy_) * dy, -math.sin(sy_) * dx + math.cos(sy_) * dy)
        gz_p, fz_p = G.grip_heights(S['surface'], h)
        a_p = G.side_poses(c_pred, 0.0, deep, gz_p, 0.03)[0] if S['grasp'] == 'side' else G.top_poses(c_pred, 0.0, fz_p, 0.10)[0]
        q_p = next((K.ik('left', *a_p, elbow=el) for el in (1, -1) if K.ik('left', *a_p, elbow=el)), None)
        stow = STOW_LEFT if (q_p and q_p['shoulder_pan'] > 0) else MP.STOW
        if OPT['fixed']:                              # scene_v0: the base stays where it is
            stow = ROBOT['stow']
        elif stow is not ROBOT['stow']:               # the fold changes only at home (open space)
            if ROBOT['at'] != 'home':
                R.leg(task, st, ROBOT['at'], 'home'); ROBOT['at'] = 'home'
            task.report('travel fold', 'the grasp reaches round the ' + ('left: mirrored fold (ring +80 deg)' if stow is STOW_LEFT
                        else 'right: normal fold (ring -80 deg)') + ', switched at home')
            task.joint_move('left', dict(stow)); ROBOT['stow'] = stow
        if ROBOT['at'] != sid and not OPT['fixed']:
            R.leg(task, st, ROBOT['at'], sid)
        ROBOT['at'] = sid
        _hook('pick_start', sid=sid, name=name)
        if not OPT['fixed']:
            restation(sid, name)
        p0 = R.positions(watch)                       # the truth: for the 'nothing else moved' / scoring reports
        p_obj = p0[name]
        if HOOKS.get('locate'):                       # perception (scene_v0): where the CAMERA sees the product
            seen = HOOKS['locate'](sid=sid, name=name)
            if seen is None:
                raise RuntimeError('perception: the product was not found near its shelf-map slot')
            p_obj = np.array([seen[0], seen[1], p0[name][2]])     # z is not used by the grasp (heights come from the map)
            err = (p_obj[:2] - p0[name][:2]) * 1000
            task.report('perception', f'seen {np.linalg.norm(err):.1f} mm from the true position ({err[0]:+.0f} / {err[1]:+.0f} '
                        f'mm world x / y; the truth is only reported, not used)')
        c = task.to_base(p_obj)[:2]
        if HOOKS.get('grasp_offset'):                 # train_pipeline noise: aim a little off the product, like a person
            c = c + np.asarray(HOOKS['grasp_offset'](sid=sid, name=name), float)
        bp, byaw = task.base_pose()
        furn = CO.boxes_to_base((OPT['scene'] or SC).furniture_boxes(), bp[:2], byaw, margin=FURN_MARGIN)

        def product_boxes(skip=()):
            """Products / fillers within 1.2 m as boxes where they rest (the scene's placement; the task product measured)."""
            out = []
            for n, it in items.items():
                if it['role'] not in ('product', 'filler') or n in skip or 'rest' not in it:
                    continue
                zb, x, y, _ = it['rest']
                if n == name:
                    x, y = p_obj[:2]
                if math.hypot(x - bp[0], y - bp[1]) > 1.2:
                    continue
                sx, sy, sz = (v / 1000 for v in SA.size(it['pkg'])); yw = math.radians(it.get('yaw', 0.0))
                ax, ay = abs(math.cos(yw)) * sx + abs(math.sin(yw)) * sy, abs(math.sin(yw)) * sx + abs(math.cos(yw)) * sy
                out.append((n, (x, y, zb + sz / 2), (ax, ay, sz)))
            return CO.boxes_to_base(out, bp[:2], byaw)
        env = furn + product_boxes()                     # the swing to the product: furniture + every product near
        env_held = furn + product_boxes(skip=(name,))    # after the pick: the carried product is not on the shelf any more
        if os.environ.get('P2T_DEBUG'):
            for nm, ctr, sz in sorted(product_boxes(), key=lambda b_: math.hypot(*b_[1][:2]))[:8]:
                print(f'      [debug] {nm:40s} base ({ctr[0]:+.3f}, {ctr[1]:+.3f}, {ctr[2]:.3f}) size {np.round(sz, 3)}', flush=True)
        def now(jaw):                             # where the queued moves end (= the robot's target when none are queued)
            return {**BL.now(), 'jaw': jaw}

        gz, fz = G.grip_heights(S['surface'], h)
        ang = math.radians(S.get('entry', 0.0))         # the hand may enter at an angle (stations_mono, 2026-11-24)
        if S['grasp'] == 'side':
            a, b, up = G.side_poses(c, ang, deep, gz, 0.03)
            out = (a[0], a[1], up[2], ang, 0.0)
            e = G._ok((a, b, up, out))
            slow = 2.5                                    # straight in / out slowly (mono_poses SLOW_IN: servo lag)
            near = min(deep / 2, 0.03)                    # TCP this far past the product's near face
            held = CO.held_box((deep / 2 - near, 0.0, h / 2 - (gz - S['surface'])), (deep, narrow, h))
            below = deep - near                           # lying in the tote: product reaches this far below the TCP
        else:
            # hand down from above; on a shelf the board above leaves little room (the forearm rides ~0.3 m over the TCP):
            # the highest approach / lift height (80 .. 25 mm over the grasp) whose pose is clear
            e = None
            # hand heading that puts the product's narrow side across the jaws (scene.product_yaw, inverted), base frame
            sx_, sy_, _ = SA.size(pkg)
            hb = K.wrap(math.radians(items[name].get('yaw', 0.0) - (90.0 if sx_ < sy_ else 0.0)) - byaw)
            why = []
            for dz in np.arange(0.08, 0.0249, -0.005):
                for yaw in (hb, K.wrap(hb + math.pi)):
                    a, b, up = G.top_poses(c, yaw, fz, dz)
                    a = up = (a[0], a[1], fz + dz, a[3], a[4])
                    e = G._ok((a, b, up))
                    if e:
                        hit = chk.check({**now(0.0), **K.ik('left', *a, elbow=e)}, env)
                        if not hit:
                            break
                        why.append((round(float(dz), 3), round(math.degrees(yaw)), hit[:3]))
                    else:
                        why.append((round(float(dz), 3), round(math.degrees(yaw)), 'no IK'))
                    e = None
                if e: break
            if not e:
                raise RuntimeError('top grasp: no approach from above fits (hand down, the forearm rides ~0.36 m over the '
                                   f'fingertips): this product cannot be picked here; {why[:2]} .. {why[-2:]}')
            out = up
            slow = None
            held = CO.held_box((fz - S['surface'] - h / 2, 0.0, 0.0), (h, narrow, deep))   # hanging under the TCP (tcp x = down)
            below = fz - S['surface']                     # upright: its bottom this far under the TCP
        if not e:
            raise RuntimeError(f'no IK for the grasp at ({c[0]:.3f}, {c[1]:.3f}) in the base frame')
        jopen = min(0.045, narrow / 2 + 0.015)
        task.report('product seen at', f'({c[0]:+.3f}, {c[1]:+.3f}) in the base frame, grip at z {gz if S["grasp"] == "side" else fz:.3f}')

        def go(q, label, held_=None, jaw=0.0, env_=None, carry=False):
            """Joint move to q without contact (collide.py offline check): straight, or through a waypoint, or swinging at
            another lift height (lift there with the arm still, swing, lift back with the arm still): a ring swing past the
            front of a shelf only fits in the gap above the products and under the next board."""
            env_ = env if env_ is None else env_
            q0 = now(jaw); q1 = {**q0, **q}
            if os.environ.get('P2T_DUMP'):                # the planning problem as JSON, to work on the planner offline
                json.dump(dict(label=label, q0=q0, q1=q1, env=[(n_, list(map(float, c_)), list(map(float, z_))) for n_, c_, z_ in env_],
                               held=None if held_ is None else [list(map(float, held_[0])), list(map(float, held_[1]))]),
                          open(os.path.join(os.environ['P2T_DUMP'], label.replace(' ', '_') + '.json'), 'w'))
            t0 = time.time()
            key = f'{sid} | {label}'
            plan = None
            if key in CACHE:                              # a plan found on an earlier run: re-check it against the scene now
                cand = [{**q0, **m} for m in CACHE[key][:-1]] + [q1]
                if chk.plan_clear(q0, cand, env_, held_):
                    plan = cand
            if plan is None:
                print(f'      planning "{label}" (offline collision search; the first time at a station can take a few minutes)', flush=True)
                plan = planner.transfer(q0, q1, env_, held_, lifts=np.arange(K.LIMITS['lift'][0], K.LIMITS['lift'][1] + 1e-6, 0.05))
                if plan is not None:
                    CACHE[key] = [{k: float(v) for k, v in m.items()} for m in plan]
                    os.makedirs(os.path.dirname(CACHE_FILE), exist_ok=True)
                    json.dump(CACHE, open(CACHE_FILE, 'w'), indent=0)
            if plan is None:
                raise RuntimeError(f'{label}: no collision-free move found (offline check; start touches '
                                   f'{chk.check(q0, env_, held_)[:3]}, goal touches {chk.check(q1, env_, held_)[:3]})')
            how = 'direct' if len(plan) == 1 else (f'{len(plan) - 1} waypoint(s)' + (f', moving at lift {plan[0]["lift"]:.2f}' if abs(plan[0]['lift'] - q0['lift']) > 1e-6 else ''))
            print(f'      plan "{label}": {how} ({time.time() - t0:.1f} s offline)', flush=True)
            # queued (BL.flush runs them): waypoint plans at PLAN_SPEED (the ring robot's geared ring lagged at full speed
            # and left the checked joint path; on the way back it swung the hand into the shelf's front post)
            for m in plan:
                BL.joint({k: v for k, v in m.items() if k != 'jaw'},
                         1.0 if len(plan) == 1 else (CARRY_SPEED if carry else PLAN_SPEED), label)
            return plan

        # unfold to a READY pose in open space (hand level, pointing at the product, READY_GAP in front of the furniture),
        # then straight in to the approach start: a swing that ends right at the shelf has to thread between the products
        ready = a
        front = c[0] - (deep if S['grasp'] == 'side' else max(narrow, deep)) / 2 - 0.03
        if ang == 0.0:
            for x in np.arange(min(a[0], front - READY_GAP), 0.12, -0.01):
                qr = K.ik('left', x, a[1], a[2], a[3], a[4], elbow=e)
                if qr and not chk.check({**now(0.0), **qr}, env):
                    ready = (float(x), a[1], a[2], a[3], a[4]); break
        else:                                             # angled entry: back out along the hand's heading
            u = np.array([math.cos(ang), math.sin(ang)])
            for t in np.arange(max(0.0, (a[0] - (front - READY_GAP)) / u[0]), 0.6, 0.01):
                p_ = np.array(a[:2]) - u * t
                if p_[0] < 0.12: break
                qr = K.ik('left', p_[0], p_[1], a[2], a[3], a[4], elbow=e)
                if qr and not chk.check({**now(0.0), **qr}, env):
                    ready = (float(p_[0]), float(p_[1]), a[2], a[3], a[4]); break
        qa = task.ik('left', ready, e)
        BL.joint({'lift': qa['lift']}, label='lift')      # the travel fold is clear at any lift
        unfold = go(qa, 'unfold to the ready pose', jaw=0.0)       # jaws closed while swinging: less to clear
        if OPT.get('lift_out'):                           # policy comparison (2026-12-04): stop at the ready pose = the
            BL.flush(env, None, 0.0)                      # IK -> policy handover point; the hook marks it (or hands over)
            task.wait(0.2)
            _hook('approach', sid=sid, name=name, ready=ready, grasp=b, out=out, elbow=e, jopen=jopen)
        if ready is not a:
            BL.line(ready, a, e, 'in to the approach')
        BL.flush(env, None, 0.0)
        task.jaw('left', jopen, 0.6)
        shot('in front of the product')
        task.cart_move('left', a, b, e, slow)
        task.jaw('left', 0.0, 1.0)
        q = task.robot.get_joint_positions()
        gap = (q[task.idx['left_finger_right']] + q[task.idx['left_finger_left']]) * 1000
        shot('grasped')
        z_grasp = R.positions(watch)[name][2]
        jaw_held = narrow / 2
        BL.line(b, up, e, 'lift the product')
        if S['grasp'] == 'side':
            BL.flush(env_held, held, jaw_held)
            task.cart_move('left', up, out, e, slow)
        if ready is not a:                                # back out level to the ready spot, then swing
            BL.line(out, (ready[0], ready[1], out[2], out[3], out[4]), e, 'back out')

        def _rise():
            rise = (R.positions(watch)[name][2] - z_grasp) * 1000
            task.report('pick', f'jaw gap {gap:.1f} mm (product {narrow*1000:.0f}), lifted {rise:.0f} mm', ok=narrow * 500 < gap < narrow * 1000 + 8 and rise > 15)   # tapered cups: gripped below the rim, narrower than their box
        BL.mark(_rise)                                    # read when the arm gets here (the moves keep going)
        if OPT.get('lift_out'):                           # pick + lift out only (policy comparison, 2026-12-04): end at the
            BL.flush(env_held, held, jaw_held)            # ready pose holding the product, clear of the shelf
            task.wait(0.5)
            pb_ = task.to_base(R.positions(watch)[name]); p0b = task.to_base(p0[name])
            held_ok = (pb_[2] - p0b[2]) > 0.015 and (p0b[0] - pb_[0]) > 0.05
            task.report('lifted out', f'product {(pb_[2]-p0b[2])*1000:.0f} mm up, {(p0b[0]-pb_[0])*1000:.0f} mm out of its spot', ok=held_ok)
            moved = {n: d for n, d in R.knocked(watch, p0).items() if n != name}
            task.report('nothing else moved', ', '.join(f'{n} {d*1000:.0f} mm' for n, d in moved.items()) or 'none over 10 mm', ok=not moved)
            _hook('pick_end', sid=sid, name=name)
            return

        # over the tote, hand down: the heading / elbow whose release pose (and the pose above it) are clear with the product
        zr = MP.TOTE_FLOOR + below + float(os.environ.get('P2T_DROP', 0.02))   # release with the product's lowest point 20 mm over the tote floor
        hi = zr + MP.TOTE_UP
        tx, ty = MP.TOTE_FLAT
        cur = now(jaw_held); keys = ('shoulder_pan', 'elbow_pan', 'wrist_pan')
        opts = []
        for yw in MP.YAWS:
            for el in (1, -1):
                qh, qr = K.ik('left', tx, ty, hi, yw, P, elbow=el), K.ik('left', tx, ty, zr, yw, P, elbow=el)
                if qh and qr:
                    opts.append((sum(abs(qh[k] - cur[k]) for k in keys), yw, el, qh))
        tote = None
        for _, yw, el, qh in sorted(opts, key=lambda o: o[0]):
            if not chk.check({**cur, **qh, 'jaw': jaw_held}, env_held, held) and \
               not chk.check({**cur, **K.ik('left', tx, ty, zr, yw, P, elbow=el), 'jaw': jaw_held}, env_held, held):
                tote = (yw, el, qh); break
        if tote is None:
            raise RuntimeError('no clear hand-down pose over the tote for this product')
        yt, et, qt = tote
        go(qt, 'swing to the tote', held, jaw_held, env_held)
        BL.mark(lambda: shot('over the tote'))
        BL.line((tx, ty, hi, yt, P), (tx, ty, zr, yt, P), et, 'down into the tote')
        BL.flush(env_held, held, jaw_held)
        rel_b = pose_b(cand[name])                    # the product in the hand just before release (for the re-grasp)
        def _tilt(tag):
            if os.environ.get('P2T_DEBUG'):
                pn_, Rn_ = pose_b(cand[name]); Rq = Rn_ @ rel_b[1].T
                print(f'      [debug] {tag}: tilt {math.degrees(math.acos(max(-1, min(1, Rq[2, 2])))):.0f} deg, moved '
                      f'{np.round((pn_ - rel_b[0]) * 1000):} mm', flush=True)
        task.jaw('left', jopen + 0.01, 0.8)
        _tilt('jaws open')
        task.wait(0.6 * PAUSE)
        _tilt('0.6 s later')
        shot('released in the tote')
        task.cart_move('left', (tx, ty, zr, yt, P), (tx, ty, hi, yt, P), et)
        _tilt('hand out')
        task.jaw('left', 0.0, 0.5)
        go({**stow, 'lift': task.arm_now('left')['lift']}, 'fold for travel', env_=env_held)
        BL.mark(lambda: _tilt('folded'))
        BL.joint({'lift': stow['lift']}, label='lift to the fold height')
        BL.flush(env_held, None, 0.0)
        task.wait(1.0 * PAUSE)
        _tilt('lift at the fold height')
        pb = task.to_base(R.positions(watch)[name])
        inside = MP.in_tote(pb[0], pb[1]) and pb[2] < MP.TOTE_FLOOR + MP.TOTE_RIM   # under the rim
        task.report('in the tote', f'product at ({pb[0]:+.3f}, {pb[1]:+.3f}, {pb[2]:.3f}) in the base frame', ok=inside)
        moved = {n: d for n, d in R.knocked(watch, p0).items() if n != name}
        task.report('nothing else moved', ', '.join(f'{n} {d*1000:.0f} mm' for n, d in moved.items()) or 'none over 10 mm', ok=not moved)
        shot('done')
        _hook('pick_end', sid=sid, name=name)

        def place_back():
            """Pick the product out of the tote and put it back where it stood. The re-grasp keeps the hand-product
            relation of the shelf grasp: the TCP of the release, moved with the product (it drops 20 mm and may slide /
            turn), so the shelf moves of the pick, run backwards, set it down on its spot."""
            if ROBOT['at'] != sid and not OPT['fixed']:
                if ROBOT['stow'] is not stow:
                    if ROBOT['at'] != 'home':
                        R.leg(task, st, ROBOT['at'], 'home'); ROBOT['at'] = 'home'
                    task.joint_move('left', dict(stow)); ROBOT['stow'] = stow
                R.leg(task, st, ROBOT['at'], sid); ROBOT['at'] = sid
                if sid in SHIFT:                          # back to where the base stood for the pick
                    S_ = st[sid]
                    task.drive_to(np.array([S_['x'] + SHIFT[sid][0], S_['y'] + SHIFT[sid][1], math.radians(S_['yaw'])]),
                                  f'{sid} (where the pick was)')
            ROBOT['at'] = sid
            print(f"\nPlace back: {name} from the tote to its spot at {sid}\n", flush=True)
            BL.steps = []
            _hook('place_start', sid=sid, name=name)
            (pr, Rr), (pn, Rn) = rel_b, pose_b(cand[name])
            Rrel = Rn @ Rr.T
            if os.environ.get('P2T_DEBUG'):
                print(f'      [debug] product at release {np.round(pr, 3)} axes (cols x y z)\n{np.round(Rr, 2)}\n'
                      f'      [debug] product now {np.round(pn, 3)}\n{np.round(Rn, 2)}', flush=True)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, Rrel[2, 2]))))
            if SA.PRODUCTS[pkg].get('shape') in ('round', 'bottle'):   # turning about its own axis doesn't matter: compare the axis
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(Rn[:, 2] @ Rr[:, 2])))))
            if tilt > 15:
                raise RuntimeError(f'the product tipped {tilt:.0f} deg in the tote: no re-grasp from above')
            dyaw = math.atan2(Rrel[1, 0], Rrel[0, 0])
            cz, sz_ = math.cos(dyaw), math.sin(dyaw)
            d = np.array([tx, ty, zr]) - pr
            g = pn + np.array([cz * d[0] - sz_ * d[1], sz_ * d[0] + cz * d[1], d[2]])
            # the lowest hand-down TCP the lift allows (IK keeps 3 mm off the bottom stop). On the EasyMech draft the tote
            # floor (0.185) is only 11 mm under it, so a thin product lying flat (chocolate, 15 mm) has its grip point
            # just below: grip up to 8 mm higher on the product (the fingertips reach 12 mm under the TCP)
            zmin = K.LIMITS['lift'][0] + 0.0035 + K.Z0 - K.TOOL * math.sin(P)
            if g[2] < zmin <= g[2] + 0.008:
                task.report('grip higher', f'{(zmin - g[2]) * 1000:.1f} mm higher on the product (lift bottom)')
                g = np.array([g[0], g[1], zmin])
            hig = g[2] + MP.TOTE_UP
            task.report('in the tote', f'slid {np.linalg.norm((pn - pr)[:2])*1000:.0f} mm, turned {math.degrees(dyaw):+.0f} deg, '
                        f'dropped {(pr - pn)[2]*1000:.0f} mm since release')
            yaws = [K.wrap(yt + dyaw)] + ([K.wrap(yt + dyaw + math.pi)] if S['grasp'] != 'side' else [])   # lying: never flip
            grab = None; why = []
            for yw in yaws:
                for el in (et, -et):
                    qh = K.ik('left', g[0], g[1], hig, yw, P, elbow=el)
                    if not (qh and K.ik('left', g[0], g[1], g[2], yw, P, elbow=el)):
                        why.append((round(math.degrees(yw)), el, 'no IK')); continue
                    hit = chk.check({**now(jopen), **qh}, env_held)
                    # a thin product lying flat (chocolate, 15 mm): the fingertips at the grip height can touch the tote
                    # floor (5 mm3 in a 2026-12-03 run, 1 mm off the earlier run's landing): grip up to 6 mm higher
                    for dz in (0.0, 0.002, 0.004, 0.006):
                        if hit: break
                        qg = K.ik('left', g[0], g[1], g[2] + dz, yw, P, elbow=el)
                        hit2 = chk.check({**now(jopen), **qg}, env_held) if qg else ['no IK']
                        if not hit2:
                            g = np.array([g[0], g[1], g[2] + dz]); break
                    else:
                        hit = hit or hit2
                    if not hit:
                        grab = (yw, el, qh); break
                    why.append((round(math.degrees(yw)), el, hit[:2]))
                if grab: break
            if grab is None:
                raise RuntimeError(f'no clear hand-down re-grasp pose over the product in the tote (grasp at '
                                   f'{np.round(g, 3)}: {why})')
            yg, eg, qh = grab
            go(qh, 'over the tote to re-grasp', jaw=0.0, env_=env_held)
            BL.flush(env_held, None, 0.0)
            task.jaw('left', jopen + 0.01, 0.6)
            task.cart_move('left', (g[0], g[1], hig, yg, P), (g[0], g[1], g[2], yg, P), eg)
            task.jaw('left', 0.0, 1.0)
            q = task.robot.get_joint_positions()
            gap2 = (q[task.idx['left_finger_right']] + q[task.idx['left_finger_left']]) * 1000
            z0 = R.positions(watch)[name][2]
            task.cart_move('left', (g[0], g[1], g[2], yg, P), (g[0], g[1], hig, yg, P), eg)
            rise2 = (R.positions(watch)[name][2] - z0) * 1000
            task.report('picked from the tote', f'jaw gap {gap2:.1f} mm, lifted {rise2:.0f} mm',
                        ok=narrow * 500 < gap2 < narrow * 1000 + 8 and rise2 > 15)
            shot('re-grasped from the tote')
            # slip in the jaws: the product's place in the hand now vs at the release (the hand-product relation the shelf
            # moves were planned with). A product sitting 5 mm low snagged the board edge on the way in and was pushed
            # 23 mm (shelf2_b2_ketchup_a02, 2026-11-24): shift the shelf moves by the slip (in the hand frame, turned to
            # the shelf heading), up only (never lower the fingers toward the board), at most 15 mm
            pa = pose_b(cand[name])[0]
            rot = lambda v, a_: np.array([math.cos(a_) * v[0] - math.sin(a_) * v[1], math.sin(a_) * v[0] + math.cos(a_) * v[1], v[2]])
            dh = rot(pa - np.array([g[0], g[1], hig]), -yg) - rot(pr - np.array([tx, ty, zr]), -yt)
            fix = -rot(dh, b[3]); fix[2] = max(fix[2], 0.0)
            if np.linalg.norm(fix) > 0.015:
                fix *= 0.015 / np.linalg.norm(fix)
            task.report('slip in the jaws', f'product {dh[0]*1000:+.0f} / {dh[1]*1000:+.0f} / {dh[2]*1000:+.0f} mm (hand '
                        f'forward / left / up) from the pick: shelf moves shifted {fix[0]*1000:+.0f} / {fix[1]*1000:+.0f} / '
                        f'{fix[2]*1000:+.0f} mm')
            sh = lambda p_: (p_[0] + fix[0], p_[1] + fix[1], p_[2] + fix[2], p_[3], p_[4])
            out_, up_ = sh(out), sh(up)
            # the pick's shelf moves backwards; set down 5 mm over the grasp height (the product drops onto the board)
            b5 = sh((b[0], b[1], b[2] + 0.005, b[3], b[4]))
            if S['grasp'] == 'side':
                start = (ready[0], ready[1], out_[2], out_[3], out_[4]) if ready is not a else out_
                go(task.ik('left', start, e), 'swing back to the shelf', held, jaw_held, env_held, carry=True)
                if ready is not a:
                    BL.line(start, out_, e, 'in to the shelf')
                BL.flush(env_held, held, jaw_held)
                task.cart_move('left', out_, up_, e, slow)
                task.cart_move('left', up_, b5, e, slow)
            else:
                go(task.ik('left', up_, e), 'swing back to the shelf', held, jaw_held, env_held, carry=True)
                BL.flush(env_held, held, jaw_held)
                task.cart_move('left', up_, b5, e, 1.5)
            task.jaw('left', jopen, 0.8)
            task.wait(0.4 * PAUSE)
            shot('set down')
            if S['grasp'] == 'side':
                task.cart_move('left', b5, a, e, slow)
                if ready is not a:
                    task.cart_move('left', a, ready, e)
            else:
                task.cart_move('left', b5, up_, e)
            task.jaw('left', 0.0, 0.5)
            go({**stow, 'lift': task.arm_now('left')['lift']}, 'fold after placing', env_=env)   # product back on its shelf
            BL.joint({'lift': stow['lift']}, label='lift to the fold height')
            BL.flush(env, None, 0.0)
            task.wait(1.0 * PAUSE)
            pf, Rf = pose_b(cand[name])
            p_start = task.to_base(START[name][0][0])
            R_start = pose_b(None, START[name][0])[1]
            dxy = np.linalg.norm(pf[:2] - p_start[:2]) * 1000
            tl = math.degrees(math.acos(max(-1.0, min(1.0, (Rf @ R_start.T)[2, 2]))))
            dyw = math.degrees(math.atan2((Rf @ R_start.T)[1, 0], (Rf @ R_start.T)[0, 0]))
            task.report('back on its spot', f'{dxy:.0f} mm from where it stood, turned {dyw:+.0f} deg, tilted {tl:.1f} deg',
                        ok=dxy < 20 and tl < 5)
            moved = {n: d_ for n, d_ in R.knocked(watch, p0).items() if n != name}
            task.report('nothing else moved', ', '.join(f'{n} {d_*1000:.0f} mm' for n, d_ in moved.items()) or 'none over 10 mm', ok=not moved)
            shot('placed back')
            _hook('place_end', sid=sid, name=name)

        CTX.clear(); CTX.update(place=place_back, sid=sid, name=name)


def _qmat(q):
    w, x, y, z = (float(v) for v in q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def pose_b(path, pose=None):
    """(position, rotation matrix) of a body in the robot's base frame, now (or of a given world pose)."""
    from isaacsim.core.prims import SingleXFormPrim
    p, q = pose if pose is not None else SingleXFormPrim(path).get_world_pose()
    _, byaw_ = task.base_pose()
    c_, s_ = math.cos(-byaw_), math.sin(-byaw_)
    Rz_ = np.array([[c_, -s_, 0], [s_, c_, 0], [0, 0, 1]])
    return task.to_base(np.array(p, float)), Rz_ @ _qmat(q)



# ---------------------------------------------------------------- products back on their shelves
from pxr import PhysicsSchemaTools          # noqa: E402  (Isaac is running when this module is imported)
from omni.physx import get_physx_simulation_interface
import omni.usd


def restore():
    """Every product / filler that moved (picked into the tote, knocked) back to where it stood at the start: a USD
    pose write = a PhysX teleport; sleep + wake zeroes its velocities. Returns how many went back."""
    sim = get_physx_simulation_interface()
    n_back = 0
    for n, bs in MOVABLE.items():
        p_now, q_now = bs[0].get_world_pose()
        p0, q0 = START[n][0]
        if np.linalg.norm(np.array(p_now) - p0) < 0.003 and abs(abs(float(np.dot(q_now, q0))) - 1) < 1e-4:
            continue
        for b_, (p, q) in zip(bs, START[n]):
            b_.set_world_pose(position=p, orientation=q)
            bid = PhysicsSchemaTools.sdfPathToInt(b_.prim_path)
            sid_ = omni.usd.get_context().get_stage_id()
            sim.put_to_sleep(sid_, bid); sim.wake_up(sid_, bid)
        n_back += 1
    if n_back:
        CTX.clear()                                   # the product in the tote went back by teleport
        task.wait(0.3)
    return n_back


def reset_robot():
    """Teleport the robot home with the normal travel fold (after an aborted pick left the arm somewhere)."""
    task.set_pose({'lift': MP.STOW['lift'], **{f'left_{k}': v for k, v in MP.STOW.items() if k != 'lift'},
                   **R._home_joints(task), 'scene_camera_pitch': math.radians(OPT['tilt'])})
    R._place_home(task)
    ROBOT.update(at='home', stow=MP.STOW)
    task.wait(0.5)


def run(sid):
    """restore the shelves, then one pick; returns (ok, text)"""
    n0 = len(task.results)
    back = restore()
    if back:
        print(f'      {back} product(s) put back where they started', flush=True)
    try:
        pick(sid)
    except RuntimeError as err:
        task.report('aborted', str(err), ok=False)
    res = [r_ for r_ in task.results[n0:] if not r_[0].startswith('  via')]   # a midway drive stop doesn't decide the pick
    ok = bool(res) and all(o for _, o, _ in res)
    bad = [f'{st_}: {t}' for st_, o, t in res if not o]
    return ok, ('OK' if ok else bad[0] if bad else 'no result')


def run_place():
    """put the last picked product back from the tote; returns (ok, text)"""
    if not CTX:
        return False, 'nothing to place back (pick a product first)'
    n0 = len(task.results)
    fn = CTX['place']; CTX.clear()
    try:
        fn()
    except RuntimeError as err:
        task.report('aborted', str(err), ok=False)
    res = [r_ for r_ in task.results[n0:] if not r_[0].startswith('  via')]
    ok = bool(res) and all(o for _, o, _ in res)
    bad = [f'{st_}: {t}' for st_, o, t in res if not o]
    return ok, ('OK' if ok else bad[0] if bad else 'no result')


# ---------------------------------------------------------------- what can be picked
# Stations where the whole pick + place passes (headless, all 19 in one session with put-back between, 2026-11-19); --all_stations
# offers every station. Impossible here: see CLAUDE.md item 29.
# Isaac-checked on the mono holder robot (2026-11-24, shoulder at x 0.18; the 4 below fail as on the ring robot)
PICKABLE = {'rack_b0_boxedCereal_l01', 'rack_b0_box_cracker_a01', 'rack_b0_boxedFood_b01', 'rack_b0_boxedFood_c01',
            'shelf_b1_milk_b01', 'shelf_b2_milk_c01', 'rack2_b0_chocolate_e01',
            'shelf2_b1_ketchup_c01', 'shelf2_b1_ketchup_i01', 'shelf2_b2_ketchup_a02', 'shelf2_b2_ketchup_c01',
            'table_cannedFood_h01', 'table_coffeeCup_b01', 'table_yogurt_a01', 'table_yogurt_c01'}
# picked fine, but the place back fails: the round bottle pivots about the jaw axis as the jaws open in the tote and
# ends leaning 51 deg (P2T_DEBUG=1 traces it), so it can't be re-grasped from above
PICK_ONLY = {'shelf_b2_milk_c01'}
# not pickable: shelf_b1_yogurt_a01 (forearm vs the board above), shelf_b2_yogurt_c01 (no IK for the grasp from that
# station), rack2_b0_cannedFood_h01 (packed run, no room for the open jaws); rack_b0_boxedFood_d01 on the mono holder
# robot since 2026-11-24 (shoulder at 0.18): the hand pushed straight in reaches shelf products only on the arm's LEFT
# from a closer stop, and at the rack's end the table keeps the base from standing there; from the one stop left (0.64 m
# out, to the right front) the jaws missed it in Isaac
NAMES = {p['package']: p['name'] for p in SC.PRODUCTS.values()}


def label(sid):
    s = st[sid]
    where = 'table' if sid.startswith('table') else sid.split('_')[0] + ' ' + sid.split('_')[1].replace('b', 'board ')
    return f"{NAMES.get(s['product'], s['product'])}  ({where})" + ('  - pick only' if sid in PICK_ONLY else '')


