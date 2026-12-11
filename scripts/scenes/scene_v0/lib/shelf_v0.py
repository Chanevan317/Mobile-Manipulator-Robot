"""scene_v0: ONE grey shelf, the robot standing still in front of it (2026-12-03, user: "scene v0 as one shelf, no need
to move the robot, where we test the stack for arm doing the task"; the store scene is scene_v1).

    import shelf_v0 as V0
    items = V0.build(stage)              # after the World exists (scene_robot.load(build=V0.build, home=V0.HOME_RAD))
    st = V0.stations()                   # one station per product, all with the same base pose

Everything physical is scene_v1's (scripts/scenes/scene_v1/lib/scene.py): the same shelf asset at the same spot (so its
invisible collider boxes are reused unchanged), the same product physics (convex decomposition, masses, fixed lids),
the same floor and lights. No walls, no other furniture, no fillers.

Where the products go (offline reach map, 2026-12-03): from one base pose the hand pushed level into the shelf reaches
only a strip ~11-14 cm wide along a board, on the base's LEFT, whatever the stand-off (0.30 .. 0.52 m) or entry angle
(+-30 deg for round products). Best: shelf front FRONT = 0.40 m ahead of the base centre: strip b +0.12 .. +0.25 m
(base frame y), the same on the 0.667 and 1.070 boards. That fits two products per board with >= scene.TASK_GAP
(50 mm) between them: 4 task products. (Short products picked from above have no reach on these boards.)
"""
import math, os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '..', '..', '..', 'common')); import repo_paths as RP   # every script folder + repo paths
import scene as SC                    # scene_v1's builder: the shelf, product physics, floor, lights
import assets as SA
import grasp_plan_mono as G

SHELF = 'shelf'                                         # scene_v1's FURNITURE key (pkg, centre, yaw, bottom z)
FRONT = 0.40                                            # shelf front this far ahead of the base centre (m)
U0 = SC.FURNITURE[SHELF][1][0]                          # shelf centre along the board (world x)
HOME = (round(U0 - 0.19, 3), round(SC.SHELF_FRONT + FRONT, 3), -90.0)   # base x, y, yaw deg: facing the shelf (-y)
HOME_RAD = (HOME[0], HOME[1], math.radians(HOME[2]))
# (package, board index (SC.SHELF_PLATES), b = product centre to the base's left, m): inside the reach strip, 50+ mm apart
LAYOUT = [(SC.MILK_B, 1, 0.130), (SC.KET_I, 1, 0.245),
          (SC.KET_C, 2, 0.130), (SC.KET_A, 2, 0.245)]
HEADING = -90.0                                         # the hand's approach heading into the shelf (world)
# Policy comparison layout (train_pipeline/compare_v0, 2026-12-04): ONE task product, the milk, centred at b 0.165 so it
# can be moved +-3 cm sideways and stay in reach (offline IK map: the level side grasp needs b >= 0.125 for the whole
# 10 cm push in); its board-1 neighbour removed (it would sit in the way), board 2 kept as distractors.
LAYOUTS = {'default': list(LAYOUT),
           'compare': [(SC.MILK_B, 1, 0.165), (SC.KET_C, 2, 0.130), (SC.KET_A, 2, 0.245)],
           # rigorous ACT tests (2026-12-10): the same + a product each side of the milk on its board, 11.5 cm centre to
           # centre (the default layout's spacing): 5 cm free each side at the milk's middle spot, ~2 cm at +-3 cm
           'compare_clutter': [(SC.MILK_B, 1, 0.165), (SC.KET_I, 1, 0.280), (SC.MILK_C, 1, 0.050),
                               (SC.KET_C, 2, 0.130), (SC.KET_A, 2, 0.245)]}


def use_layout(name):
    """Pick the product layout before build() / stations() / rest() are called."""
    LAYOUT[:] = LAYOUTS[name]


def short(pkg):
    return pkg.replace('food_processed_', '').replace('food_condiment_', '').replace('food_', '')


def rest():
    """{pkg: (surface z, x, y, heading)}: the product centre 40 mm in from the board's front edge (as scene_v1)."""
    out = {}
    for pkg, k, b in LAYOUT:
        yaw = SC.product_yaw(pkg, HEADING); d = SC.footprint(pkg, yaw, HEADING)
        out[pkg] = (SC.SHELF_PLATES[k], HOME[0] + b, SC.SHELF_FRONT - 0.04 - d / 2, HEADING)
    return out


def furniture_boxes():
    """The shelf's collider boxes (world, axis-aligned): what the pick planner avoids (pick_place_mono scene=)."""
    pkg, xy, yaw, zb = SC.FURNITURE[SHELF]
    return SC._collider_boxes(SHELF, pkg, xy)


def stations():
    """{sid: station} in scene_v1's stations.json format, every one at HOME (the base never drives)."""
    st = {'home': dict(x=HOME[0], y=HOME[1], yaw=HOME[2])}
    for pkg, k, b in LAYOUT:
        z, x, y, hd = rest()[pkg]
        narrow, deep, h = G.dims(pkg)
        st[f'shelf_b{k}_{short(pkg)}'] = dict(
            x=HOME[0], y=HOME[1], yaw=HOME[2], grasp='top' if h <= G.TOP_H else 'side', reach=round(HOME[1] - y, 3),
            offset=b, entry=0, product=pkg, board=f'shelf_b{k}', surface=z, target=[x, y], task=True)
    return st


def build(stage, root='/World/store', products=True, fill=0.0, seed=0, dynamic_fillers=True, **_):
    """Floor, lights, the shelf, the LAYOUT products. Returns items like scene_v1's build (fill / seed ignored)."""
    from pxr import Usd, UsdGeom, UsdPhysics, UsdLux, UsdShade, Sdf, Gf
    if SC.Usd is None:                 # scene.py imported before Isaac started: its helpers need pxr in its globals
        SC.Usd, SC.UsdGeom, SC.UsdPhysics, SC.UsdLux, SC.UsdShade, SC.Sdf, SC.Gf = Usd, UsdGeom, UsdPhysics, UsdLux, UsdShade, Sdf, Gf
    UsdGeom.Xform.Define(stage, Sdf.Path(root))
    SC._floor(stage, root); SC._lights(stage, root)
    pkg, xy, yaw, zb = SC.FURNITURE[SHELF]
    slot, asset, rng = SC._slot(stage, f'{root}/{SHELF}', pkg, xy, yaw, zb)
    SC._make_static(asset)
    SC._box_colliders(stage, root, asset, SC._collider_boxes(SHELF, pkg, xy))
    out = {SHELF: dict(pkg=pkg, role=SA.FURNITURE[pkg]['role'], slot=str(slot.GetPath()),
                       bodies=[str(b.GetPath()) for b in SC._bodies(asset)], yaw=yaw, range=rng)}
    if not products:
        return out
    for pkg, (z, x, y, hd) in rest().items():
        yw = SC.product_yaw(pkg, hd)
        name = pkg.replace('food_', '')
        slot, asset, rng = SC._slot(stage, f'{root}/{name}', pkg, (x, y), yw, z + SC.DROP, lay=SA.PRODUCTS[pkg].get('lay', False))
        for c in SC._colliders(asset):
            UsdPhysics.MeshCollisionAPI.Apply(c).CreateApproximationAttr('convexDecomposition')
        SC._set_product_mass(asset, SA.PRODUCTS[pkg]['mass'])
        SC._fix_joints(stage, asset)
        out[name] = dict(pkg=pkg, role='product', slot=str(slot.GetPath()), bodies=[str(b.GetPath()) for b in SC._bodies(asset)],
                         rest=(z, x, y, hd), yaw=yw, range=rng)
    return out
