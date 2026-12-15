"""Hand + held-object perception for the wrist camera (hand-following experiment, 2026-12-14). Run in lerobot_env.

HandTracker: MediaPipe Hand Landmarker (21 points per hand, ~30 fps on the CPU) on the 640 x 360 RGB wrist picture.
Per frame -> Hand: palm centre (pixels and -1..1 offsets from the picture centre), palm size in pixels (wrist -> middle
finger knuckle), a ROUGH distance from that size, open / closed (fingers straight), and the hand's box.

ObjectInHand: OWLv2 (the sim's milk finder, perception_v0) in a background thread, a few times a second, on the area
round the hand: is something other than the hand there? Answers with a little memory (2 of the last 3 looks) so one
miss or one false hit does not flip the decision.

Model file: ~/.cache/mm_models/hand_landmarker.task (MediaPipe, Apache-2.0; downloaded 2026-12-14).
"""
import math, os, threading, time
from dataclasses import dataclass, field
import numpy as np

MODEL = os.path.expanduser('~/.cache/mm_models/hand_landmarker.task')
PALM_M = 0.085           # wrist -> middle-finger knuckle of an adult hand (m), for the rough distance
PALM_W_M = 0.065         # index -> little-finger knuckle (m)
HFOV_DEG = 87.0          # wrist camera at 1080p, from the user's open palm held at 30 cm (2026-12-14: palm 95 px,
                         # knuckles 66 px on the 640-wide picture -> f ~335 px). Calibrated on THIS user's hand.
W, H = 640, 360
JAW_V = 0.78            # the gripper's jaws fill the picture below this height (fraction; camera at its 2026-12-14 tilt)
TIPS, PIPS = (8, 12, 16, 20), (6, 10, 14, 18)    # finger tips / middle joints (index .. little finger)
PALM = (0, 5, 9, 17)                             # wrist + index / middle / little knuckles


@dataclass
class Hand:
    pts: np.ndarray                 # 21 x 2 pixels
    centre: tuple                   # palm centre (u, v) pixels
    offset: tuple                   # (x, y) -1..1 from the picture centre (+x right, +y down)
    palm_px: float
    dist_m: float                   # rough
    fingers_out: int                # 0..4 straight fingers (thumb not counted)
    box: tuple                      # u0, v0, u1, v1 (pixels, landmarks only)
    score: float = 0.0

    @property
    def open(self):
        return self.fingers_out >= 4


def focal_px(hfov=HFOV_DEG, w=W):
    return (w / 2) / math.tan(math.radians(hfov / 2))


class HandTracker:
    def __init__(self, model=MODEL):
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions, vision
        if not os.path.exists(model):
            raise SystemExit(f'no hand model at {model}: curl -L -o {model} https://storage.googleapis.com/mediapipe-models/'
                             'hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task')
        self.mp = mp
        opts = vision.HandLandmarkerOptions(base_options=BaseOptions(model_asset_path=model),
                                            running_mode=vision.RunningMode.VIDEO, num_hands=1,
                                            min_hand_detection_confidence=0.6, min_hand_presence_confidence=0.6,
                                            min_tracking_confidence=0.5)
        self.lm = vision.HandLandmarker.create_from_options(opts)
        self.t_ms = 0

    def __call__(self, rgb):
        """rgb H x W x 3 uint8 -> Hand or None."""
        h, w = rgb.shape[:2]
        self.t_ms = max(self.t_ms + 1, int(time.monotonic() * 1000))
        r = self.lm.detect_for_video(self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=np.ascontiguousarray(rgb)), self.t_ms)
        if not r.hand_landmarks:
            return None
        p = np.array([[q.x * w, q.y * h] for q in r.hand_landmarks[0]])
        c = p[list(PALM)].mean(0)
        palm = float(np.linalg.norm(p[9] - p[0]))
        # distance from the LARGEST-looking palm measure (wrist -> middle knuckle 8.5 cm, index -> little knuckle 6.5 cm):
        # a hand turned or tilted looks smaller = further away; using the largest keeps the estimate on the NEAR side
        scale = max(palm / PALM_M, float(np.linalg.norm(p[5] - p[17])) / PALM_W_M)
        wr = p[0]
        out = sum(np.linalg.norm(p[t] - wr) > 1.15 * np.linalg.norm(p[q] - wr) for t, q in zip(TIPS, PIPS))
        sc = float(r.handedness[0][0].score) if r.handedness else 0.0
        return Hand(pts=p, centre=(float(c[0]), float(c[1])), offset=(float(2 * c[0] / w - 1), float(2 * c[1] / h - 1)),
                    palm_px=palm, dist_m=focal_px(w=w) / max(scale, 1.0), fingers_out=int(out),
                    box=(float(p[:, 0].min()), float(p[:, 1].min()), float(p[:, 0].max()), float(p[:, 1].max())), score=sc)


class Owl:
    """OWLv2 base (the sim's milk finder, perception_v0.MODEL), for any transformers version: 5.x renamed
    post_process_object_detection -> post_process_grounded_object_detection (perception_v0 runs in env_isaaclab's 4.x)."""
    MODEL = 'google/owlv2-base-patch16-ensemble'

    def __init__(self, device='cuda'):
        import torch
        from transformers import Owlv2Processor, Owlv2ForObjectDetection
        self.torch, self.dev = torch, device
        self.proc = Owlv2Processor.from_pretrained(self.MODEL)
        self.m = Owlv2ForObjectDetection.from_pretrained(self.MODEL).to(device).eval()

    def __call__(self, rgb, prompts, thresh):
        from PIL import Image
        im = Image.fromarray(rgb)
        inp = self.proc(text=[list(prompts)], images=im, return_tensors='pt').to(self.dev)
        with self.torch.no_grad():
            out = self.m(**inp)
        s = max(im.size)                                   # OWLv2 pads the image to a square
        ts = self.torch.tensor([[s, s]])
        pp = getattr(self.proc, 'post_process_object_detection', None)
        r = (pp(out, threshold=thresh, target_sizes=ts) if pp else
             self.proc.post_process_grounded_object_detection(out, threshold=thresh, target_sizes=ts))[0]
        return [(b.tolist(), float(sc), prompts[int(l)]) for b, sc, l in zip(r['boxes'], r['scores'], r['labels'])]


PROMPTS = ['an object held in a hand', 'a bottle', 'a cup', 'a box', 'a can', 'a phone', 'a ball', 'a toy', 'a tool']


class ObjectInHand:
    """Background OWLv2 on the area round the hand. update(rgb, hand) hands it the newest frame; .holding / .box read."""

    def __init__(self, thresh=0.15, device='cuda'):
        self.det = Owl(device=device)
        self.thresh, self.job, self.hist = thresh, None, []
        self.holding, self.box, self.label, self.score, self.hz = False, None, '', 0.0, 0.0
        self.lock, self.run = threading.Lock(), True
        threading.Thread(target=self._loop, daemon=True).start()

    def update(self, rgb, hand):
        with self.lock:
            self.job = (rgb, hand)

    def _loop(self):
        t_last = time.time()
        while self.run:
            with self.lock:
                job, self.job = self.job, None
            if job is None:
                time.sleep(0.01); continue
            rgb, hand = job
            found = None
            if hand is not None:
                u0, v0, u1, v1 = hand.box
                cx, cy, s = (u0 + u1) / 2, (v0 + v1) / 2, max(u1 - u0, v1 - v0) * 1.1     # crop ~2.2 x the hand
                X0, Y0 = int(max(0, cx - s)), int(max(0, cy - s))
                X1, Y1 = int(min(rgb.shape[1], cx + s)), int(min(rgb.shape[0], cy + s))
                crop = rgb[Y0:Y1, X0:X1]
                if crop.shape[0] > 20 and crop.shape[1] > 20:
                    ca = crop.shape[0] * crop.shape[1]
                    ha = max(1.0, (u1 - u0) * (v1 - v0))
                    for b, sc, lab in sorted(self.det(crop, PROMPTS, self.thresh), key=lambda x: -x[1]):
                        bb = (b[0] + X0, b[1] + Y0, b[2] + X0, b[3] + Y0)
                        a = (bb[2] - bb[0]) * (bb[3] - bb[1])
                        if a > 0.8 * ca:                                 # the whole crop: background / the hand itself
                            continue
                        iw = max(0, min(bb[2], u1) - max(bb[0], u0)); ih = max(0, min(bb[3], v1) - max(bb[1], v0))
                        inter = iw * ih
                        if inter / (a + ha - inter) > 0.6:              # the same box as the hand: it IS the hand
                            continue
                        if inter <= 0:                                   # not touching the hand
                            continue
                        jaw = max(0.0, bb[3] - max(bb[1], JAW_V * rgb.shape[0])) / max(bb[3] - bb[1], 1.0)
                        if jaw > 0.5:                                    # mostly in the jaw strip: the gripper itself
                            continue
                        found = (bb, sc, lab); break
            self.hist = (self.hist + [found is not None])[-3:]
            now = time.time(); self.hz = 0.8 * self.hz + 0.2 / max(now - t_last, 1e-3); t_last = now
            self.holding = sum(self.hist) >= 2
            self.box, self.score, self.label = (found[0], found[1], found[2]) if found else (None, 0.0, '')

    def close(self):
        self.run = False


def draw(bgr, hand, obj=None, text=''):
    """Landmarks, palm centre, box of the held object, status line (on a BGR picture, in place)."""
    import cv2
    if hand is not None:
        for a, b in ((0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12),
                     (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (0, 17), (17, 18), (18, 19), (19, 20)):
            cv2.line(bgr, tuple(map(int, hand.pts[a])), tuple(map(int, hand.pts[b])), (0, 220, 0), 1)
        cv2.circle(bgr, tuple(map(int, hand.centre)), 6, (0, 0, 255), -1)
    if obj is not None and obj.box is not None:
        b = list(map(int, obj.box))
        cv2.rectangle(bgr, (b[0], b[1]), (b[2], b[3]), (255, 160, 0) if obj.holding else (160, 160, 160), 2)
        cv2.putText(bgr, f'{obj.label} {obj.score:.2f}', (b[0], max(12, b[1] - 4)), 0, 0.45, (255, 160, 0), 1)
    h, w = bgr.shape[:2]
    cv2.line(bgr, (0, int(JAW_V * h)), (w, int(JAW_V * h)), (90, 90, 90), 1)     # jaw strip (ignored for objects)
    cv2.drawMarker(bgr, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 16, 1)
    cv2.putText(bgr, text, (8, 22), 0, 0.55, (0, 0, 0), 3); cv2.putText(bgr, text, (8, 22), 0, 0.55, (255, 255, 255), 1)
