"""scene_v0: save scene-camera frames (colour + depth + camera intrinsics / pose) with the TRUE product positions, to test
perception offline (detectors, depth -> 3D) against the truth. The truth is for scoring only, never for picking.

    OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python scripts/scenes/scene_v0/capture_frames.py \
        --out DIR [--lifts 0.2,0.4,0.6] [--tilts 20,35,50]
Writes DIR/<k>_lift<L>_tilt<T>.png (colour), .npy (depth, m, 0 = none) and frames.json:
    K (3x3), res, cam_T_world? no: T_world_cam (4x4, optical frame: x right, y down, z forward), base pose,
    products {name: dict(pkg, world centre, size (x, y, z m), box2d [u0, v0, u1, v1] = projected 3D box corners)}.
The arm stays folded (the travel fold); only the lift and the scene camera's pitch change.
"""
import argparse, json, math, os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, '..', '..', 'common')); import repo_paths as RP
ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--lifts', default='0.2,0.4,0.6')
ap.add_argument('--tilts', default='20,35,50')
args = ap.parse_args()

import shelf_v0 as V0
import scene_robot as R
app = R.start_app(True)
import numpy as np
from PIL import Image
import cameras as CAM
import assets as SA
from isaacsim.core.prims import SingleXFormPrim
task, items, watch = R.load(app, True, fill=0.0, build=V0.build, home=V0.HOME_RAD)
cams = task.cams
os.makedirs(args.out, exist_ok=True)
W, H = CAM.SCENE['res']
f = (W / 2) / math.tan(math.radians(CAM.SCENE['hfov'] / 2))
K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])
link = SingleXFormPrim(os.path.dirname(cams['scene'].prim_path))       # the scene_camera_optical link


def T_of(prim):
    p, q = prim.get_world_pose(); w, x, y, z = [float(v) for v in q]
    Rm = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                   [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                   [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4); T[:3, :3] = Rm; T[:3, 3] = np.asarray(p, float); return T


def box2d(T_wc, centre, size, yaw):
    """Pixel box of the product's 3D box (centre, size x / y / z, turned yaw about z) projected with K."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for dx in (-1, 1):
        for dy in (-1, 1):
            for dz in (-1, 1):
                lx, ly = dx * size[0] / 2, dy * size[1] / 2
                pts.append([centre[0] + c * lx - s * ly, centre[1] + s * lx + c * ly, centre[2] + dz * size[2] / 2, 1.0])
    P = (np.linalg.inv(T_wc) @ np.array(pts).T)[:3]
    if np.any(P[2] <= 0.01):
        return None
    uv = (K @ P)[:2] / P[2]
    return [float(uv[0].min()), float(uv[1].min()), float(uv[0].max()), float(uv[1].max())]


frames = []
k = 0
for lift in [float(v) for v in args.lifts.split(',')]:
    for tilt in [float(v) for v in args.tilts.split(',')]:
        task.q_goal[task.idx['scene_camera_pitch']] = math.radians(tilt)
        task.joint_move('left', {'lift': lift})
        task.wait(1.0)
        fr = CAM.capture(task, cams)
        T = T_of(link)
        prods = {}
        for n, it in items.items():
            if it['role'] != 'product':
                continue
            Tb = T_of(SingleXFormPrim(it['bodies'][0]))
            sx, sy, sz = (v / 1000 for v in SA.size(it['pkg']))
            # the body origin is not always the box centre: use the slot's bounding range for the centre offset
            r0, r1 = np.array(it['range'][0]), np.array(it['range'][1])
            ctr = T_of(SingleXFormPrim(it['slot'])) @ np.r_[(r0 + r1) / 2, 1.0]
            yaw = math.radians(it['yaw'])
            prods[n] = dict(pkg=it['pkg'], centre=ctr[:3].tolist(), size=[sx, sy, sz], yaw=it['yaw'],
                            body=Tb[:3, 3].tolist(), box2d=box2d(T, ctr[:3], (sx, sy, sz), yaw))
        stem = f'{k:02d}_lift{lift:.2f}_tilt{tilt:.0f}'
        Image.fromarray(fr['scene_rgb']).save(os.path.join(args.out, stem + '.png'))
        np.save(os.path.join(args.out, stem + '.npy'), fr['scene_depth'])
        bp, byaw = task.base_pose()
        frames.append(dict(stem=stem, lift=lift, tilt=tilt, T_world_cam=T.tolist(), base=[*map(float, bp[:2]), float(byaw)],
                           products=prods))
        vis = sum(1 for p in prods.values() if p['box2d'] and p['box2d'][2] > 0 and p['box2d'][0] < W and p['box2d'][3] > 0 and p['box2d'][1] < H)
        print(f'{stem}: {vis} / {len(prods)} products in view', flush=True)
        k += 1
json.dump(dict(K=K.tolist(), res=[W, H], camera=CAM.SCENE['model'], frames=frames), open(os.path.join(args.out, 'frames.json'), 'w'), indent=1)
print('wrote', args.out, flush=True)
app.close()
