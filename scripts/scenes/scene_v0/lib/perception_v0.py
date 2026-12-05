"""Where is the product? From the scene camera (colour + depth), not from the simulator (2026-12-03, user: "start with
option A on v0": an open-vocabulary detector, no training).

    import perception_v0 as PV
    det = PV.Detector()                                       # OWLv2 on the GPU (first use downloads ~0.6 GB)
    seen = PV.locate_for(task, cams, det, station)            # -> dict(xy, z, box, score, label, frame) or None

Steps: LOOK (lift + scene-camera tilt to the pose that views the station's board, arm folded) -> DETECT (OWLv2, the
product's text prompt) -> SELECT (of the boxes, the one whose 3D position is nearest the slot the shelf map gives,
within SELECT_R; the detector's label is reported, not trusted: on the v0 frames OWLv2 found 16 / 19 products but
labelled 5 of them wrong) -> LOCATE (depth pixels in the box's middle 50 % -> median = the near face; + half the
product's depth along the view ray = its centre). Offline on 9 v0 frames (2026-12-03): 5 mm median, 10 mm at 90 %,
13 mm max from the true position (sim depth: no noise yet). Detector choice: OWLv2 base (Apache-2.0) over Grounding
DINO tiny / base: same position accuracy and speed (~0.4 s), more products found, fewer false boxes.
"""
import math
import numpy as np

MODEL = 'google/owlv2-base-patch16-ensemble'
THRESH = 0.12                 # detector score threshold (low: SELECT by position does the filtering)
SAVE_DIR = __import__('os').environ.get('PERCEPTION_SHOW')   # save each look's detections here
SELECT_R = 0.08               # m: a detection further than this from the expected slot is not the product
# look pose per board (shelf_v0.LAYOUT board index): lift, scene camera tilt (deg). Captured frames 2026-12-03: board 1
# fully in view at lift 0.40 / tilt 20..35, board 2 at lift 0.60 / tilt 35..50
LOOK = {1: (0.40, 30.0), 2: (0.60, 35.0)}
# what the detector is asked for (what the product looks like, not its name: "ketchup bottle" barely found the YELLOW a02)
PROMPT = {'milk_b01': 'milk carton', 'ketchup_i01': 'red ketchup bottle', 'ketchup_c01': 'red ketchup bottle',
          'ketchup_a02': 'yellow squeeze bottle'}


class Detector:
    def __init__(self, model=MODEL, device='cuda'):
        import torch
        from transformers import Owlv2Processor, Owlv2ForObjectDetection
        self.torch, self.dev = torch, device
        self.proc = Owlv2Processor.from_pretrained(model)
        self.m = Owlv2ForObjectDetection.from_pretrained(model).to(device).eval()

    def __call__(self, rgb, prompts, thresh=THRESH):
        """rgb HxWx3 uint8, prompts [str] -> [(box [u0, v0, u1, v1], score, prompt)]."""
        from PIL import Image
        im = Image.fromarray(rgb)
        inp = self.proc(text=[list(prompts)], images=im, return_tensors='pt').to(self.dev)
        with self.torch.no_grad():
            out = self.m(**inp)
        s = max(im.size)                                   # OWLv2 pads the image to a square
        r = self.proc.post_process_object_detection(out, threshold=thresh, target_sizes=self.torch.tensor([[s, s]]))[0]
        return [(b.tolist(), float(sc), prompts[int(l)]) for b, sc, l in zip(r['boxes'], r['scores'], r['labels'])]


def intrinsics():
    import cameras as CAM
    W, H = CAM.SCENE['res']
    f = (W / 2) / math.tan(math.radians(CAM.SCENE['hfov'] / 2))
    return np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])


def camera_pose(cams):
    """4x4 world pose of the scene camera's optical frame (x right, y down, z forward): the robot's own kinematics on the
    real robot; here read from the link it is mounted on."""
    import os
    from isaacsim.core.prims import SingleXFormPrim
    p, q = SingleXFormPrim(os.path.dirname(cams['scene'].prim_path)).get_world_pose()
    w, x, y, z = [float(v) for v in q]
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                 [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                 [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = np.asarray(p, float)
    return T


def box_to_xy(box, depth, K, T, deep):
    """Product centre (world x, y) and near-face height z from a box: median of the depth points in the box's middle
    50 % (the near face), then deep / 2 further along the view ray, flat on the floor. None if too few depth points."""
    u0, v0, u1, v1 = box
    du, dv = (u1 - u0) / 4, (v1 - v0) / 4
    vs, us = np.mgrid[int(v0 + dv):int(v1 - dv), int(u0 + du):int(u1 - du)]
    ok = (vs >= 0) & (vs < depth.shape[0]) & (us >= 0) & (us < depth.shape[1])
    vs, us = vs[ok], us[ok]
    z = depth[vs, us]; keep = z > 0
    if keep.sum() < 10:
        return None
    vs, us, z = vs[keep], us[keep], z[keep]
    P = np.stack([(us - K[0, 2]) / K[0, 0] * z, (vs - K[1, 2]) / K[1, 1] * z, z, np.ones_like(z)])
    W = np.median((T @ P)[:3], axis=1)
    ray = W[:2] - T[:2, 3]; ray /= np.linalg.norm(ray)
    return W[:2] + ray * deep / 2, float(W[2])


def box_size(box, depth, K):
    """Real width / height (m) of what the box covers, at its median depth."""
    u0, v0, u1, v1 = [int(round(v)) for v in box]
    z = depth[max(v0, 0):max(v1, 1), max(u0, 0):max(u1, 1)]; z = z[z > 0]
    if z.size < 10:
        return None
    zm = float(np.median(z))
    return (u1 - u0) * zm / K[0, 0], (v1 - v0) * zm / K[1, 1]


def fits(size, dims):
    """Does the box's real size match the product (narrow side or depth across, height up)? A box over empty shelf or
    over the board edge does not (shift test 2026-12-03: such a box at the empty slot was chosen over the product). Width up to 2.2x: a
    leaning bottle (ketchup_i01) gives a box ~2x its width."""
    if size is None:
        return False
    w, h = size; narrow, deep, ht = dims
    return 0.6 * min(narrow, deep) <= w <= 2.2 * max(narrow, deep) and 0.6 * ht <= h <= 1.4 * ht


def locate_for(task, cams, det, S, board, short, dims, log=print):
    """LOOK at the station's board, DETECT, SELECT near the slot, LOCATE. S: the station (its 'target' = the slot centre
    from the shelf map), dims = (narrow, deep, height) m of the product. Returns dict(xy, z_face, box, score, label,
    n_boxes) or None. Leaves the lift / tilt at the look pose.
    SELECT: boxes whose real size fits the product, whose seen face is between the board and the product's top, and
    that lie within SELECT_R of the slot; of those, the best score
    for the product's own prompt (then any prompt); the distance only breaks ties. (Nearest-to-slot first, the old rule,
    picked a false box on the empty slot when the product had been moved 4 cm: the map, not the camera, decided.)"""
    import cameras as CAM
    lift, tilt = LOOK[board]
    task.q_goal[task.idx['scene_camera_pitch']] = math.radians(tilt)
    task.joint_move('left', {'lift': lift})
    task.wait(0.3)
    for _ in range(12):                 # flush the renderer: with a busy GPU a capture could still show the camera from
        task.world.render()             # BEFORE the look move (2026-12-05: lower view + depth with the new pose -> the
    fr = CAM.capture(task, cams)        # product placed wrong, 'none within 80 mm' in up to 2 / 3 of the trials)
    K, T = intrinsics(), camera_pose(cams)
    want = PROMPT.get(short, short.replace('_', ' '))
    dets = det(fr['scene_rgb'], [want] + [p for p in set(PROMPT.values()) if p != want])
    best = None
    for box, sc, lab in dets:
        if not fits(box_size(box, fr['scene_depth'], K), dims):
            continue
        r = box_to_xy(box, fr['scene_depth'], K, T, dims[1])
        if r is None:
            continue
        if not S['surface'] <= r[1] <= S['surface'] + dims[2]:      # on another board (or the floor)
            continue
        d = float(np.linalg.norm(r[0] - np.asarray(S['target'][:2])))
        key = (lab == want, sc, -d)
        if d <= SELECT_R and (best is None or key > best['key']):
            best = dict(xy=r[0], z_face=r[1], box=box, score=sc, label=lab, dist=d, key=key)
    if best is not None:
        best['n_boxes'] = len(dets)
    if SAVE_DIR:                                   # a picture of what the detector saw (PERCEPTION_SHOW=<dir>)
        import os
        from PIL import Image, ImageDraw
        im = Image.fromarray(fr['scene_rgb']).convert('RGB'); d = ImageDraw.Draw(im)
        for box, sc, lab in dets:
            ch = best is not None and box == best['box']
            d.rectangle(box, outline=(0, 255, 0) if ch else (255, 80, 80), width=3 if ch else 1)
            d.text((box[0] + 2, box[1] + 2), f'{lab} {sc:.2f}' + ('  <- chosen' if ch else ''), fill=(255, 255, 0))
        os.makedirs(SAVE_DIR, exist_ok=True)
        path = os.path.join(SAVE_DIR, f'look_{len(os.listdir(SAVE_DIR)):02d}_{short}.png')
        im.resize((im.width * 2, im.height * 2)).save(path); log(f'      perception picture: {path}')
    log(f'      perception: {len(dets)} box(es), ' + (f'chose "{best["label"]}" {best["score"]:.2f}, {best["dist"] * 1000:.0f} mm '
        f'from the shelf-map slot' if best else f'none within {SELECT_R * 1000:.0f} mm of the shelf-map slot'))
    return best
