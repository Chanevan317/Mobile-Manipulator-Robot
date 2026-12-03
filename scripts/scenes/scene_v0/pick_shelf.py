"""scene_v0: the mono robot standing still in front of ONE grey shelf, picking its products into the tote and putting
them back (lib/shelf_v0.py; the pick / place itself is scene_v1's lib/pick_place_mono.py with fixed=True: no driving).
The test bench for the arm's stack (user 2026-12-03).

    OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python scripts/scenes/scene_v0/pick_shelf.py
    ... --headless [--place]           every product once (pick, + put back with --place), PASS / FAIL, then exit
    ... --headless --stations a,b       only these (names: shelf_b1_milk_b01, shelf_b1_ketchup_i01, shelf_b2_ketchup_c01,
                                        shelf_b2_ketchup_a02)
    ... --headless --out DIR            also the two camera views side by side at each stage
    ... --loop N                        window: N random picks (each put back) before handing over to the panel; -1 = forever
    ... --tilt 40                       scene camera pitch (deg, + = down)
In the window: a "Shelf v0" panel (product, Pick, Place back, Pick + place back, Put products back, Reset robot) and the
scene / wrist camera views. Close the window to exit.
"""
import argparse, os, random, sys, time
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '..', '..', 'common')); import repo_paths as RP   # every script folder + repo paths
ap = argparse.ArgumentParser()
ap.add_argument('--headless', action='store_true')
ap.add_argument('--place', action='store_true', help='headless: put each product back after its pick')
ap.add_argument('--stations', default='', help='headless: comma-separated stations (default: all)')
ap.add_argument('--out', default='', help='headless: folder for camera pictures at each stage')
ap.add_argument('--loop', type=int, default=0, help='window: N random pick + place back first (-1 = forever)')
ap.add_argument('--tilt', type=float, default=40.0)
ap.add_argument('--perception', action='store_true', help='= --find camera')
ap.add_argument('--find', default='truth', choices=('truth', 'map', 'camera'),
                help='where the pick aims: truth = the simulator\'s product position (a cheat), map = the shelf-map slot only '
                '(blind), camera = the scene camera (OWLv2 + depth, lib/perception_v0.py)')
ap.add_argument('--shift', default='', help='"dx,dy" m (world): move every product this far from its slot before its pick, '
                'WITHOUT telling the robot (tests whether the pick follows the product; dy < 0 = deeper into the shelf)')
args = ap.parse_args()
if args.perception:
    args.find = 'camera'

import shelf_v0 as V0
import scene_robot as R
st = V0.stations()
picks = [n for n in st if n != 'home']
app = R.start_app(args.headless)
import cameras as CAM
task, items, watch = R.load(app, args.headless, fill=0.0, build=V0.build, home=V0.HOME_RAD)
import pick_place_mono as PP
PP.init(task, items, watch, st, tilt=args.tilt, headless=args.headless, out=args.out or None, scene=V0, fixed=True)
PP.ROBOT['at'] = 'home'
if args.find == 'map':                            # blind: aim at the shelf map's slot, whatever is there
    PP.HOOKS['locate'] = lambda sid, name: st[sid]['target'][:2]
if args.find == 'camera':
    import perception_v0 as PV
    import grasp_plan_mono as G
    DET = PV.Detector()

    def _locate(sid, name):
        S = st[sid]; board = int(S['board'][-1])
        r = PV.locate_for(task, task.cams, DET, S, board, V0.short(S['product']), G.dims(S['product']))
        return None if r is None else r['xy']
    PP.HOOKS['locate'] = _locate


if args.shift:
    SHIFT = [float(v) for v in args.shift.split(',')]

    def _shift(sid, name):
        """Teleport the product (all its bodies) by SHIFT: a PhysX teleport + sleep / wake (as pick_place_mono.restore)."""
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools
        import omni.usd
        sim = get_physx_simulation_interface(); sid_ = omni.usd.get_context().get_stage_id()
        for b in PP.MOVABLE[name]:
            p, q = b.get_world_pose()
            b.set_world_pose(position=np.asarray(p) + np.array([SHIFT[0], SHIFT[1], 0.0]), orientation=q)
            bid = PhysicsSchemaTools.sdfPathToInt(b.prim_path); sim.put_to_sleep(sid_, bid); sim.wake_up(sid_, bid)
        task.wait(0.3)
        print(f'      moved {name} by {SHIFT[0] * 1000:+.0f} / {SHIFT[1] * 1000:+.0f} mm (world x / y) from its slot; the '
              f'robot is not told', flush=True)
    PP.HOOKS['pick_chosen'] = _shift
import numpy as np


def label(sid):
    return f"{V0.short(st[sid]['product'])} (board {st[sid]['board'][-1]})"


if args.headless:
    todo = args.stations.split(',') if args.stations else picks
    res = []
    for sid in todo:
        print(f'\n================ {sid}', flush=True)
        t0 = task.t
        ok, txt = PP.run(sid); tp = task.t - t0
        if ok and args.place:
            t1 = task.t; ok, t2 = PP.run_place(); txt = f'pick OK ({tp:.1f} s), place {t2} ({task.t - t1:.1f} s)'
        res.append((sid, ok, txt))
        print(f'---------------- {sid}: {txt}', flush=True)
    print('\nRESULTS')
    for sid, ok, txt in res:
        print(f'  {"PASS" if ok else "FAIL"}  {sid:24s} {txt}')
    PP.close(); task.summary()
    app.close()
    sys.exit(0)

# ---------------------------------------------------------------- window: camera views + panel
from omni.kit.viewport.utility import create_viewport_window
import omni.ui as ui
cams = task.cams
sres, wres = CAM.SCENE['res'], CAM.WRIST['res']
views = [create_viewport_window('Scene camera', width=sres[0] + 20, height=sres[1] + 45, camera_path=cams['scene'].prim_path),
         create_viewport_window('Wrist camera', width=wres[0] + 20, height=wres[1] + 45, camera_path=cams['left_wrist'].prim_path)]
for v, r in zip(views, (sres, wres)):
    try:
        v.viewport_api.resolution = r
    except Exception:
        pass
import numpy as np                                   # (the viewport looks from behind the robot: scene_robot.load)

state = {'req': None, 'busy': False, 'sel': 0, 'loop': args.loop}
win = ui.Window('Shelf v0', width=480, height=200, position_x=40, position_y=90)
with win.frame:
    with ui.VStack(spacing=6, height=0):
        with ui.HStack(height=24):
            ui.Label('Product', width=70)
            combo = ui.ComboBox(0, *[label(n) for n in picks])
        with ui.HStack(height=30, spacing=6):
            ui.Button('Pick into the tote', clicked_fn=lambda: state.update(req='pick') if not state['busy'] else None)
            ui.Button('Place back', clicked_fn=lambda: state.update(req='place') if not state['busy'] else None)
            ui.Button('Pick + place back', clicked_fn=lambda: state.update(req='both') if not state['busy'] else None)
        with ui.HStack(height=26, spacing=6):
            ui.Button('Loop (random)', clicked_fn=lambda: state.update(loop=-1))
            ui.Button('Stop loop', clicked_fn=lambda: state.update(loop=0))
            ui.Button('Put products back', clicked_fn=lambda: state.update(req='restore') if not state['busy'] else None)
            ui.Button('Reset robot', clicked_fn=lambda: state.update(req='reset') if not state['busy'] else None)
        status = ui.Label('choose a product', word_wrap=True)
combo.model.get_item_value_model().add_value_changed_fn(lambda m: state.update(sel=m.as_int))
LAYOUT = CAM.arrange(views, panel=win)             # keep the returned subscription alive
print('pick_shelf: use the "Shelf v0" panel; close the window to exit.', flush=True)
try:
    while app.is_running():
        req, state['req'] = state['req'], None
        if req is None and state['loop'] != 0 and not state['busy']:
            state['sel'] = random.randrange(len(picks)); combo.model.get_item_value_model().set_value(state['sel'])
            state['loop'] -= state['loop'] > 0; req = 'both'
        if req in ('pick', 'both'):
            sid = picks[state['sel']]; state['busy'] = True; status.text = f'picking {label(sid)} ...'
            t0 = task.t; ok, txt = PP.run(sid)
            status.text = f"{label(sid)}: {'in the tote' if ok else 'FAILED: ' + txt}  ({task.t - t0:.1f} s)"
            print('status:', status.text, flush=True)
            req = 'place' if (ok and req == 'both') else None
            state['busy'] = False
        if req == 'place':
            state['busy'] = True; t0 = task.t; ok, txt = PP.run_place()
            status.text = f"{'back on its spot' if ok else 'FAILED: ' + txt}  ({task.t - t0:.1f} s)"
            print('status:', status.text, flush=True)
            state['busy'] = False
        elif req == 'restore':
            status.text = f'{PP.restore()} product(s) put back'
        elif req == 'reset':
            PP.reset_robot(); status.text = 'robot reset (teleported to its pose, arm folded)'
        elif req is None:
            task.step_once()
except SystemExit:                                    # window closed (proto_task.tick raises it)
    pass
PP.close()
app.close()
