"""Make the sim's perfect depth look like the real scene camera's (Orbbec Gemini 2: active stereo IR, 50 mm baseline).
Added 2026-12-07 (user: "add depth noise to the recordings").

    import depth_noise as DN
    p = DN.episode_params(rng)                 # once per episode: how noisy the camera is this time
    noisy_mm = DN.apply(depth_mm, p, rng, rgb) # every frame (uint16 mm in, uint16 mm out, 0 = no depth)

The raw recordings stay clean; the noise is added when converting (to_lerobot.py --depth_noise) and when testing
(eval_cmp.py --depth_noise), with new random noise every frame, so the noise level can be changed without recording again.

What a stereo depth camera gets wrong, and how it is copied here (numbers per episode, drawn in episode_params):
  1. grain        each pixel off by sigma * z^2 (stereo error grows with distance squared; sigma 0.006-0.014 /m:
                  1.5-3.5 mm at 0.5 m, matching "< 2 % at 2 m")
  2. wobble       a smooth bulge / dip over the picture, also ~ z^2 (stereo matching on a slightly wrong calibration)
  3. steps        depth comes from a disparity measured in 1/8 pixels: depth snaps to steps (~2 mm at 0.5 m)
  4. edges        no depth in a 1-4 pixel band along every depth jump (the matcher can't decide: "flying pixels" removed)
  5. shadows      no depth for 2-8 pixels beside the near side of a jump (one camera sees behind the object, the other
                  doesn't)
  6. holes        random blobs without depth (0.2-2 % of the picture)
  7. dark / shiny with the colour picture: very dark pixels (absorb the IR pattern) and blown-out ones (reflections)
                  lose their depth half of the time
Depth beyond the camera's range (0.15-10 m) is already cut by the sim.
"""
import math

import cv2
import numpy as np

HFOV = 86.0          # deg, the depth is aligned to the 86 deg colour picture (cameras.SCENE_GEMINI2)
BASELINE = 0.05      # m
SUBPIXEL = 8         # disparity steps per pixel


def episode_params(rng):
    return dict(sigma=float(rng.uniform(0.006, 0.014)), wobble=float(rng.uniform(0.002, 0.006)),
                edge=int(rng.integers(1, 5)), shadow=int(rng.integers(2, 9)), holes=float(rng.uniform(0.002, 0.02)),
                dark=0.5)


def apply(depth_mm, p, rng, rgb=None):
    d = np.asarray(depth_mm)
    H, W = d.shape
    z = d.astype(np.float32) / 1000.0
    valid = z > 0
    z2 = z * z
    out = z + rng.standard_normal((H, W)).astype(np.float32) * p['sigma'] * z2                                  # 1
    out += cv2.resize(rng.standard_normal((9, 16)).astype(np.float32), (W, H), interpolation=cv2.INTER_CUBIC) \
        * p['wobble'] * z2                                                                                        # 2
    f = (W / 2) / math.tan(math.radians(HFOV / 2))                                                                # 3
    disp = np.where(valid, f * BASELINE / np.maximum(out, 1e-3), 0)
    disp = np.round(disp * SUBPIXEL) / SUBPIXEL
    out = np.where(disp > 0, f * BASELINE / np.maximum(disp, 1e-6), 0).astype(np.float32)
    bad = ~valid
    jump = 0.03 + 0.03 * z                                                                                        # 4, 5
    dx = np.zeros((H, W), np.float32); dx[:, 1:] = z[:, 1:] - z[:, :-1]          # > 0: the right pixel is farther
    dy = np.zeros((H, W), np.float32); dy[1:] = z[1:] - z[:-1]
    edges = ((np.abs(dx) > jump) | (np.abs(dy) > jump)) & valid
    if p['edge'] > 1:                                                            # a band edge px wide
        bad |= cv2.dilate(edges.astype(np.uint8), np.ones((p['edge'],) * 2, np.uint8)) > 0
    else:
        bad |= edges
    near_left = (dx > jump).astype(np.uint8)                                      # near object on the left of the jump
    if p['shadow'] > 0:
        k = np.zeros((1, 2 * p['shadow'] + 1), np.uint8); k[0, :p['shadow'] + 1] = 1   # spreads to the right only
        bad |= cv2.dilate(near_left, k) > 0
    blob = cv2.resize(rng.standard_normal((H // 12, W // 12)).astype(np.float32), (W, H), interpolation=cv2.INTER_CUBIC)
    bad |= blob > np.quantile(blob, 1 - p['holes'])                                                                # 6
    if rgb is not None:                                                                                           # 7
        lum = np.asarray(rgb, np.float32).mean(-1) / 255.0
        odd = (lum < 0.06) | (lum > 0.97)
        bad |= odd & (rng.random((H, W)) < p['dark'])
    out[bad] = 0
    return np.clip(np.round(out * 1000.0), 0, 65535).astype(np.uint16)


# ---------------------------------------------------------------- wrist: Orbbec Gemini 305 (2026-12-11, sim trial)
# PASSIVE stereo from the two colour cameras, 18 mm baseline (datasheet v1.0): no IR pattern, so depth needs texture:
# plain, evenly lit surfaces (a white carton face, the grey board) lose depth; the datasheet's own note: "requires
# textured or feature-rich objects". Figures used: spatial precision <= 1 % at 50 cm, accuracy +-1.8 % at 50 cm,
# Min-Z 40 mm (cut by the sim, cameras.WRIST_G305). Same 7 effects as above, with:
#   grain  sigma 0.010-0.030 /m (x z^2: 2.5-7.5 mm at 0.5 m, 0.1-0.3 mm at 0.1 m)
#   wobble 0.010-0.030 /m (x z^2; the +-1.8 % accuracy)
#   steps  1/8-pixel disparity on the 640-wide 94 deg picture with the 18 mm baseline
#   bland  no depth where the colour picture has no texture: local luminance spread (11 x 11) under 'bland' (per
#          episode 0.010-0.025 of full scale), lost in patches (about half of the bland area)
G305 = dict(hfov=94.0, baseline=0.018)


def episode_params_g305(rng):
    return dict(sigma=float(rng.uniform(0.010, 0.030)), wobble=float(rng.uniform(0.010, 0.030)),
                edge=int(rng.integers(1, 4)), shadow=int(rng.integers(1, 5)), holes=float(rng.uniform(0.002, 0.02)),
                dark=0.5, bland=float(rng.uniform(0.010, 0.025)))


def apply_g305(depth_mm, p, rng, rgb):
    """Gemini 305 wrist depth: uint16 mm in / out (0 = no depth). rgb (H x W x 3 uint8, same view) is needed: passive
    stereo depends on the picture's texture."""
    d = np.asarray(depth_mm)
    H, W = d.shape
    z = d.astype(np.float32) / 1000.0
    valid = z > 0
    z2 = z * z
    out = z + rng.standard_normal((H, W)).astype(np.float32) * p['sigma'] * z2
    out += cv2.resize(rng.standard_normal((9, 15)).astype(np.float32), (W, H), interpolation=cv2.INTER_CUBIC) * p['wobble'] * z2
    f = (W / 2) / math.tan(math.radians(G305['hfov'] / 2))
    disp = np.where(valid, f * G305['baseline'] / np.maximum(out, 1e-3), 0)
    disp = np.round(disp * SUBPIXEL) / SUBPIXEL
    out = np.where(disp > 0, f * G305['baseline'] / np.maximum(disp, 1e-6), 0).astype(np.float32)
    bad = ~valid
    jump = 0.01 + 0.03 * z                                     # closer range than the scene camera: smaller jumps count
    dx = np.zeros((H, W), np.float32); dx[:, 1:] = z[:, 1:] - z[:, :-1]
    dy = np.zeros((H, W), np.float32); dy[1:] = z[1:] - z[:-1]
    edges = ((np.abs(dx) > jump) | (np.abs(dy) > jump)) & valid
    bad |= (cv2.dilate(edges.astype(np.uint8), np.ones((p['edge'],) * 2, np.uint8)) > 0) if p['edge'] > 1 else edges
    if p['shadow'] > 0:
        k = np.zeros((1, 2 * p['shadow'] + 1), np.uint8); k[0, :p['shadow'] + 1] = 1
        bad |= cv2.dilate((dx > jump).astype(np.uint8), k) > 0
    blob = cv2.resize(rng.standard_normal((H // 12, W // 12)).astype(np.float32), (W, H), interpolation=cv2.INTER_CUBIC)
    bad |= blob > np.quantile(blob, 1 - p['holes'])
    lum = np.asarray(rgb, np.float32).mean(-1) / 255.0
    bad |= ((lum < 0.06) | (lum > 0.97)) & (rng.random((H, W)) < p['dark'])
    # bland: the matcher compares 11 x 11 windows; a window without texture has no match. Lost in PATCHES (the matcher
    # fills some plain areas from their textured borders, loses others whole), not pixel by pixel: low-frequency noise
    # decides which half of the bland area goes
    m = cv2.blur(lum, (11, 11)); spread = np.sqrt(np.maximum(cv2.blur(lum * lum, (11, 11)) - m * m, 0))
    patch = cv2.resize(rng.standard_normal((H // 20, W // 20)).astype(np.float32), (W, H), interpolation=cv2.INTER_CUBIC)
    bad |= (spread < p['bland']) & (patch > 0.0)
    out[bad] = 0
    return np.clip(np.round(out * 1000.0), 0, 65535).astype(np.uint16)
