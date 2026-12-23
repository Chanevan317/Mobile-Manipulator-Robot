"""Static (gravity) torque of every left-arm joint over random poses in the joint limits, + payload at the TCP.
Run: python checks/torque_scan.py mini.urdf [payload_kg=0.2] [n=20000]. Stall: URDF effort (geared joints 3.8, direct 1.9 N m)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import sys, math, numpy as np, xml.etree.ElementTree as ET
r = ET.parse(sys.argv[1]).getroot(); PAY = float(sys.argv[2]) if len(sys.argv) > 2 else 0.2; N = int(sys.argv[3]) if len(sys.argv) > 3 else 20000
G = 9.81
J = {j.find('child').get('link'): j for j in r.findall('joint')}; JN = {j.get('name'): j for j in r.findall('joint')}
L = {l.get('name'): l for l in r.findall('link')}
f = lambda s: [float(v) for v in s.split()]
def T(xyz, rpy):
    a, b, c = rpy; ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    M = np.eye(4); M[:3, :3] = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]]) @ np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]]) @ np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]]); M[:3, 3] = xyz; return M
def rot(a, q):
    a = np.array(a) / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); M = np.eye(4); M[:3, :3] += math.sin(q) * K + (1 - math.cos(q)) * K @ K; return M
def fk(link, q):
    ch = []
    while link in J: ch.append(J[link]); link = J[link].find('parent').get('link')
    M = np.eye(4)
    for j in ch[::-1]:
        o = j.find('origin'); M = M @ T(f(o.get('xyz')), f(o.get('rpy')))
        if j.get('type') == 'revolute': M = M @ rot(f(j.find('axis').get('xyz')), q.get(j.get('name'), 0))
    return M
def sub(l): return [l] + sum((sub(c) for c, j in J.items() if j.find('parent').get('link') == l), [])
ARM = ['left_shoulder_pitch', 'left_shoulder_roll', 'left_elbow_pitch', 'left_forearm_roll', 'left_wrist_pitch', 'left_wrist_pan']
SUBS = {jn: sub(JN[jn].find('child').get('link')) for jn in ARM}
MASS = {}
for ln, l in L.items():
    i = l.find('inertial')
    if i is not None: MASS[ln] = (float(i.find('mass').get('value')), np.array(f(i.find('origin').get('xyz'))))
def taus(q):
    out = {}
    for jn in ARM:
        j = JN[jn]; P = fk(j.find('parent').get('link'), q) @ T(f(j.find('origin').get('xyz')), f(j.find('origin').get('rpy')))
        p0, ax = P[:3, 3], P[:3, :3] @ np.array(f(j.find('axis').get('xyz'))); t = 0
        for ln in SUBS[jn]:
            if ln in MASS: m, c = MASS[ln]; M = fk(ln, q); t += np.cross(M[:3, :3] @ c + M[:3, 3] - p0, [0, 0, -m * G]) @ ax
        t += np.cross(fk('left_tcp', q)[:3, 3] - p0, [0, 0, -PAY * G]) @ ax
        out[jn] = abs(t)
    return out
rng = np.random.default_rng(0); lim = {jn: (float(JN[jn].find('limit').get('lower')), float(JN[jn].find('limit').get('upper'))) for jn in ARM}
stall = {jn: float(JN[jn].find('limit').get('effort')) for jn in ARM}
res = {jn: [] for jn in ARM}; worst = {}
for _ in range(N):
    q = {jn: rng.uniform(*lim[jn]) for jn in ARM}
    t = taus(q)
    for jn in ARM:
        res[jn].append(t[jn] / stall[jn])
        if t[jn] / stall[jn] > worst.get(jn, (0,))[0]: worst[jn] = (t[jn] / stall[jn], {k: round(math.degrees(v)) for k, v in q.items()})
print(f'payload {PAY*1000:.0f} g, {N} random poses in the limits; load = gravity torque / stall')
print(f'{"joint":22s} {"stall":>6s} {"median":>7s} {"95 %":>6s} {"max":>6s}  {"> 50 %":>7s} {"> 100 %":>8s}  worst pose (deg)')
for jn in ARM:
    a = np.array(res[jn])
    print(f'{jn[5:]:22s} {stall[jn]:6.1f} {np.median(a)*100:6.0f}% {np.percentile(a, 95)*100:5.0f}% {a.max()*100:5.0f}%  {(a > .5).mean()*100:6.1f}% {(a > 1).mean()*100:7.1f}%  {worst[jn][1]}')
