"""IK planning for handover_demo.py, run in worker processes (numpy + scipy only, no simulator).
Isaac's physics step holds Python's global lock, so planning in a thread of the sim process crawled, and planning in the
sim loop itself froze the window for seconds. The demo forks these workers before Isaac starts and sends them jobs.
Poses are (position, approach, hand x or None, jaw, weight), as in the demo."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import numpy as np
import mini_ik

_K = None


def _k():
    global _K
    if _K is None: _K = mini_ik.Mini()
    return _K


def die_with_parent():
    """worker initializer: Linux kills this worker when the sim process ends (Isaac exits with os._exit, so the pool's
    own shutdown never runs)"""
    try:
        import ctypes, signal
        ctypes.CDLL('libc.so.6').prctl(1, signal.SIGTERM)          # PR_SET_PDEATHSIG
    except Exception:
        pass


def ping():
    _k()
    return True


def ik(side, pos, approach, jaw, q0, lift, xaxis=None, w_jaw=0.3, w_x=0.3, restarts=6):
    return _k().ik(side, np.asarray(pos, float), tuple(approach), tuple(jaw), q0=q0, lift=lift,
                   xaxis=None if xaxis is None else tuple(xaxis), w_jaw=w_jaw, w_x=w_x, restarts=restarts)


def plan(side, poses, q, lift, fallbacks, mem=None):
    """IK for each pose, seeded from the one before. Seeds in order: last time's answer for this pose (mem; the loop
    repeats every second cycle), the chained pose, then the fallbacks; the first one on target wins.
    Returns (joint dicts, [(position error m, angle error deg)])."""
    K = _k(); arm = [f'{side}_{n}' for n in mini_ik.ARM]
    q = dict(q); out, errs = [], []
    for k, (p_, ap, xa, ja, w_) in enumerate(poses):
        cands = []
        if mem and k < len(mem) and mem[k]: cands.append(({**q, **mem[k]}, 1))
        cands.append((q, 3))
        cands += [({**q, **f}, 1) for f in fallbacks]
        best = None
        for q0_, rs in cands:
            qs_, e_, a_ = K.ik(side, np.asarray(p_, float), tuple(ap), tuple(ja), q0=q0_, lift=lift,
                               xaxis=None if xa is None else tuple(xa), w_jaw=w_, w_x=w_, restarts=rs)
            sc = e_ * 1000 + a_ / 2 + 0.5 * sum(abs(qs_[n] - q[n]) for n in arm)      # also: short joint moves
            if best is None or sc < best[0]: best = (sc, qs_, e_, a_)
            if e_ < 0.003 and a_ < 3.0: break
        _, qs, e, a = best
        q.update({n: qs[n] for n in arm}); out.append({n: qs[n] for n in arm}); errs.append((e, a))
    return out, errs


def scan(side, p_t, apf, jf, xf, lift, seeds, slow_seeds):
    """lowest TCP height (from p_t up by 8 cm, 5 mm steps) where the arm reaches the hand frame: a level hand reaches only
    a thin band. Quick tries first (1 restart per seed); if none works, again with random restarts.
    Returns (z, arm joints) or (None, None)."""
    K = _k(); arm = [f'{side}_{n}' for n in mini_ik.ARM]
    for sd, rs in ((seeds, 1), (slow_seeds, 6)):
        for z in np.arange(p_t[2], p_t[2] + 0.08 + 1e-6, 0.005):
            for q0_ in sd:
                q_, e_, a_ = K.ik(side, np.array([p_t[0], p_t[1], z]), tuple(apf), tuple(jf), q0=q0_, lift=lift,
                                  xaxis=tuple(xf), w_jaw=3.0, w_x=3.0, restarts=rs)
                if e_ <= 0.003 and a_ <= 3.0: return float(z), {n: q_[n] for n in arm}
    return None, None


def place_guess(side, frame, pos_xy, lift, seeds):
    """rough place pose (hand level over the spot) found once with the slow search: a seed for the real place scan"""
    K = _k(); arm = [f'{side}_{n}' for n in mini_ik.ARM]
    ap, ja, xa = frame
    best = None
    for z in (0.985, 0.975, 0.995):
        for q0_ in seeds:
            q_, e_, a_ = K.ik(side, np.array([pos_xy[0], pos_xy[1], z]), tuple(ap), tuple(ja), q0=q0_, lift=lift,
                              xaxis=tuple(xa), w_jaw=3.0, w_x=3.0)
            if best is None or e_ * 1000 + a_ < best[0]: best = (e_ * 1000 + a_, q_)
        if best[0] < 3.0: break
    return best[0], {n: best[1][n] for n in arm}
