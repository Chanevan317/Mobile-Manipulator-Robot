import sys, math, numpy as np, xml.etree.ElementTree as ET
r = ET.parse(sys.argv[1]).getroot(); G = 9.81
J = {j.find('child').get('link'): j for j in r.findall('joint')}
L = {l.get('name'): l for l in r.findall('link')}
def T(xyz, rpy):
    a, b, c = rpy; ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    M = np.eye(4); M[:3, :3] = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]]) @ np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]]) @ np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]]); M[:3, 3] = xyz; return M
def rot(a, q):
    a = np.array(a) / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); M = np.eye(4); M[:3, :3] += math.sin(q) * K + (1 - math.cos(q)) * K @ K; return M
def f(s): return [float(v) for v in s.split()]
def fk(link, q):
    ch = []
    while link in J: ch.append(J[link]); link = J[link].find('parent').get('link')
    M = np.eye(4)
    for j in ch[::-1]:
        o = j.find('origin'); M = M @ T(f(o.get('xyz')), f(o.get('rpy')))
        if j.get('type') == 'revolute': M = M @ rot(f(j.find('axis').get('xyz')), q.get(j.get('name'), 0))
    return M
def sub(l): return [l] + sum((sub(c) for c, j in J.items() if j.find('parent').get('link') == l), [])
def tau(jn, child, q, pay):
    j = [x for x in r.findall('joint') if x.get('name') == jn][0]; P = fk(j.find('parent').get('link'), q) @ T(f(j.find('origin').get('xyz')), f(j.find('origin').get('rpy')))
    p0, ax = P[:3, 3], P[:3, :3] @ np.array(f(j.find('axis').get('xyz'))); t = 0
    for ln in sub(child):
        i = L[ln].find('inertial')
        if i is None: continue
        m = float(i.find('mass').get('value')); M = fk(ln, q); c = M[:3, :3] @ np.array(f(i.find('origin').get('xyz'))) + M[:3, 3]
        t += np.cross(c - p0, [0, 0, -m * G]) @ ax
    pt = fk('left_tcp', q)[:3, 3]; t += np.cross(pt - p0, [0, 0, -pay * G]) @ ax; return abs(t)
q = {'left_shoulder_pitch': -math.pi / 2}       # arm straight out forward, level (worst case for the pitch joints)
mass = lambda ls: sum(float(L[l].find('inertial/mass').get('value')) for l in ls if L[l].find('inertial') is not None)
print('arm mass beyond shoulder pitch %.0f g, beyond elbow %.0f g, beyond wrist pitch %.0f g' % (1000 * mass(sub('left_shoulder')), 1000 * mass(sub('left_forearm')), 1000 * mass(sub('left_wrist'))))
sp = fk('left_shoulder', q)[:3, 3]; print('reach shoulder axis -> TCP %.3f m' % np.linalg.norm(fk('left_tcp', q)[:3, 3] - sp))
for pay in (0, 0.1, 0.2, 0.3):
    print(f'payload {pay*1000:3.0f} g:', '  '.join(f'{n} {tau(jn, c, q, pay):.2f} N m ({100*tau(jn, c, q, pay)/s:.0f} %)' for n, jn, c, s in
          (('shoulder', 'left_shoulder_pitch', 'left_shoulder', 3.8), ('elbow', 'left_elbow_pitch', 'left_forearm', 3.8), ('wrist', 'left_wrist_pitch', 'left_wrist', 1.9))))
