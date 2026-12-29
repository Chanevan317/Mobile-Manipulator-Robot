"""Objects for the shape-only policy test (no simulator here: numbers only).

Every object is sized for the mini: its narrow side fits the gripper (Fin Ray jaws open ~52 mm) and it weighs 20-90 g.
Two kinds:
  random    generated shapes: box, cylinder, bottle (body + neck), flat (a thin standing pack). Sizes drawn per object.
  simready  the 15 SimReady products of scene_v1, scaled down to fit the gripper (narrow side 26-38 mm), standing upright.

Split (user 2026-12-29: "random + real held out"):
  train     random shapes with the TRAIN size ranges + the 10 TRAIN_SR products
  unseen    the 5 HELD_OUT products + random shapes with sizes OUTSIDE the train ranges (UNSEEN ranges below)
Sizes are in metres. spec = dict(kind, shape, size=(x, y, z) as it stands (x = narrow side), parts=[...], mass, ...).
"""
import math

import numpy as np

# SimReady packages (scene_v1/lib/assets.py PRODUCTS): which are trained on and which are only tested
TRAIN_SR = ['food_processed_boxedFood_b01', 'food_processed_boxedFood_d01', 'food_box_cracker_a01',
            'food_processed_boxedCereal_l01', 'food_processed_yogurt_a01', 'food_processed_cannedFood_h01',
            'food_beverage_coffeeCup_b01', 'food_processed_milk_b01', 'food_processed_ketchup_c01',
            'food_condiment_ketchup_a02']
HELD_OUT = ['food_processed_boxedFood_c01', 'food_processed_yogurt_c01', 'food_processed_milk_c01',
            'food_processed_ketchup_i01', 'food_processed_chocolate_e01']
# real sizes (mm, x y z as the package stands) from scene_v1 assets.PRODUCTS (chocolate stood up here, not lying)
SR_SIZE = {
    'food_processed_boxedFood_b01': (37, 129, 130), 'food_processed_boxedFood_c01': (35, 135, 190),
    'food_processed_boxedFood_d01': (48, 104, 210), 'food_box_cracker_a01': (164, 72, 213),
    'food_processed_boxedCereal_l01': (60, 140, 200), 'food_processed_yogurt_a01': (63, 63, 51),
    'food_processed_yogurt_c01': (70, 70, 110), 'food_processed_cannedFood_h01': (54, 94, 51),
    'food_beverage_coffeeCup_b01': (67, 67, 102), 'food_processed_milk_b01': (68, 66, 152),
    'food_processed_milk_c01': (60, 60, 123), 'food_processed_ketchup_c01': (55, 55, 191),
    'food_processed_ketchup_i01': (55, 55, 175), 'food_condiment_ketchup_a02': (45, 74, 145),
    'food_processed_chocolate_e01': (15, 60, 165)}

# random shape size ranges (m): narrow side w (across the jaws), long side l, height h
TRAIN = dict(box=dict(w=(0.022, 0.038), l=(0.030, 0.080), h=(0.050, 0.120)),
             cylinder=dict(d=(0.024, 0.038), h=(0.045, 0.120)),
             bottle=dict(d=(0.026, 0.038), h=(0.080, 0.130), neck=(0.30, 0.45), neck_d=(0.45, 0.70)),
             flat=dict(w=(0.014, 0.022), l=(0.050, 0.090), h=(0.070, 0.130)))
# unseen sizes: just outside each train range (thinner / fatter / shorter / taller), never drawn in training
UNSEEN = dict(box=dict(w=[(0.018, 0.022), (0.038, 0.041)], l=(0.030, 0.095), h=[(0.042, 0.050), (0.120, 0.135)]),
              cylinder=dict(d=[(0.020, 0.024), (0.038, 0.041)], h=[(0.040, 0.045), (0.120, 0.135)]),
              bottle=dict(d=[(0.022, 0.026), (0.038, 0.041)], h=[(0.070, 0.080), (0.130, 0.140)], neck=(0.30, 0.45), neck_d=(0.45, 0.70)),
              flat=dict(w=[(0.011, 0.014), (0.022, 0.025)], l=(0.050, 0.100), h=[(0.060, 0.070), (0.130, 0.140)]))
SHAPES = ('box', 'cylinder', 'bottle', 'flat')
MASS = (0.020, 0.090)          # kg (payload < 100 g)
SR_NARROW = (0.026, 0.038)     # scaled SimReady narrow side
SR_MAX_H = 0.135               # and never taller than this


def _u(rng, r):
    """uniform in a range, or in one of several ranges (picked at random)"""
    if isinstance(r, list):
        r = r[rng.integers(len(r))]
    return float(rng.uniform(*r))


def random_shape(rng, shape, split='train'):
    R = (TRAIN if split == 'train' else UNSEEN)[shape]
    if split != 'train' and rng.random() < 0.5:          # unseen: half of the time only ONE size is outside the range
        R = dict(R); keep = [k for k in R if isinstance(R[k], list)]
        k = keep[rng.integers(len(keep))]
        R = {kk: (TRAIN[shape][kk] if (kk != k and kk in TRAIN[shape]) else v) for kk, v in R.items()}
    if shape in ('box', 'flat'):
        w, l, h = _u(rng, R['w']), _u(rng, R['l']), _u(rng, R['h'])
        l = max(l, w)
        parts = [dict(geom='box', size=(w, l, h), z0=0.0)]
        size = (w, l, h)
    elif shape == 'cylinder':
        d, h = _u(rng, R['d']), _u(rng, R['h'])
        parts = [dict(geom='cyl', d=d, h=h, z0=0.0)]
        size = (d, d, h)
    else:                                                # bottle: body + shoulder-less neck on top
        d, h = _u(rng, R['d']), _u(rng, R['h'])
        fn, fd = _u(rng, R['neck']), _u(rng, R['neck_d'])
        hb = h * (1 - fn)
        parts = [dict(geom='cyl', d=d, h=hb, z0=0.0), dict(geom='cyl', d=d * fd, h=h * fn, z0=hb)]
        size = (d, d, h)
    return dict(kind='random', shape=shape, size=size, parts=parts, mass=float(rng.uniform(*MASS)))


def simready(rng, pkg):
    sx, sy, sz = (v / 1000.0 for v in SR_SIZE[pkg])
    narrow = min(sx, sy)
    s = rng.uniform(*SR_NARROW) / narrow
    s = min(s, SR_MAX_H / sz)
    shape = 'round' if abs(sx - sy) < 0.003 else 'box'
    return dict(kind='simready', shape=shape, pkg=pkg, scale=float(s),
                size=(sx * s, sy * s, sz * s), mass=float(rng.uniform(*MASS)))


def sample(rng, split='train', p_simready=0.3):
    """one object spec for this split"""
    if split == 'train':
        if rng.random() < p_simready:
            return simready(rng, TRAIN_SR[rng.integers(len(TRAIN_SR))])
        return random_shape(rng, SHAPES[rng.integers(len(SHAPES))], 'train')
    if split == 'unseen':                                # half held-out products, half out-of-range random shapes
        if rng.random() < 0.5:
            return simready(rng, HELD_OUT[rng.integers(len(HELD_OUT))])
        return random_shape(rng, SHAPES[rng.integers(len(SHAPES))], 'unseen')
    raise ValueError(split)


def footprint_r(spec):
    """radius of the object's footprint circle (for spacing)"""
    return 0.5 * math.hypot(spec['size'][0], spec['size'][1])
