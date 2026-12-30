"""Whole bill of materials for the mini robot + its leader station (2026-12-23, user: "finalize the whole bom").

Reads every CAD/mini_*/fasteners.csv and print_list.csv (so the counts follow the CAD after each export) and adds the
bought parts that are not screws (servos, boards, power, cameras, cables), written by hand in PARTS below.
Writes docs/mini_build/bom.md (for people) and docs/mini_build/bom.csv (for a spreadsheet).

Run from robots/mini:  python export/make_bom.py   (no CAD libraries needed, takes < 1 s)

STATUS: 'have' = the user said they have it; 'buy' = to order; 'check' = not confirmed, count what you have first.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import csv, os, re
from collections import OrderedDict

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
CAD = os.path.join(REPO, 'CAD')
OUT = os.path.join(REPO, 'docs', 'mini_build')

GROUPS = ['robot arms (x 2)', 'torso', 'head', 'leader station', 'lift stand']


def rows(sub, name):
    with open(os.path.join(CAD, sub, name), newline='') as f:
        return list(csv.DictReader(f))


# ---------------------------------------------------------------- fasteners (from the CSVs)
def norm(kind, size, length):
    """-> (key, label) for one fastener kind, or None when the row is not a fastener."""
    k, s, L = kind.lower(), size.strip(), str(length).strip()
    m = re.match(r'(M\d)', s)
    sz = m.group(1) if m else s
    try: L = f'{float(L):g}'
    except ValueError: L = ''
    if 'insert' in k:
        if sz == 'M5': return ('ins M5', 'M5 heat-set insert (7 mm OD, about 8 mm long)')
        return ('ins M3', 'M3 heat-set insert (your kit, 5.0 mm OD, 5.7 mm long)')
    if 'hex-head' in k: return (f'hexb {sz}x{L}', f'{sz} x {L} hex-head bolt (DIN 933)' + (f' + {sz} drop-in T-nut (20-series slot)' if 't-nut' in k else ''))
    if 't-nut' in k:   return (f'tnut {sz}x{L}', f'{sz} x {L} socket head + {sz} drop-in T-nut (20-series slot)' if L else f'{sz} drop-in T-nut (20-series slot)')
    if 'hex nut' in k: return (f'nut {sz}', f'{sz} hex nut')
    if 'washer' in k:  return (f'fwash {sz}', f'{sz} fender washer (20 mm outside)') if 'fender' in k else (f'wash {sz}', f'{sz} washer')
    if 'tripod' in k:  return ('tripod', '1/4-20 UNC x 5/16" (8 mm) camera screw')
    if 'wood screw' in k: return (f'wood {s}x{L}', f'wood screw {s} x {L} mm, pan head')
    if 'selftap' in k or 'self-tap' in k or 'servo case' in k:
        L = L or '6'
        return (f'st {sz}x{L}', f'{sz} x {L} self-tapping (Phillips, like the SO-100 servo case screws)')
    if 'shcs' in k or 'socket head' in k:
        return (f'sh {sz}x{L}', f'{sz} x {L} socket head (DIN 912)')
    return None


def fasteners():
    """{key: [label, {group: qty}, [where...]]} + the non-fastener rows of the leader list."""
    F, other = OrderedDict(), []

    def add(key_label, group, qty, where):
        if key_label is None or not qty: return
        key, label = key_label
        e = F.setdefault(key, [label, {g: 0 for g in GROUPS}, []])
        e[1][group] += int(qty)
        e[2].append(f'{group.split(" ")[0]}: {where}')

    for r in rows('mini/arm', 'fasteners.csv'):
        add(norm(r['kind'], r['size'], r['length_mm']), GROUPS[0], r['qty_two_arms'], r['where'])
    for r in rows('mini/torso', 'fasteners.csv'):
        q = r['qty'] or ('4' if 'servo case' in r['kind'] else '')        # pan servo: 4 x M2 x 6 (no count in the CSV)
        n = norm(r['kind'], r['size'], r['length_mm'])
        if n is None: other.append(('torso', r['kind'], r['size'], q, r['where'])); continue
        if 'optional' in r['where']: q = '0'                               # spare floor bosses: only when used
        add(n, GROUPS[1], q, r['where'])
    for r in rows('mini/head', 'fasteners.csv'):
        n = norm(r['kind'], r['size'], r['length_mm'])
        if n is None: other.append(('head', r['kind'], r['size'], r['qty'], r['where'])); continue
        add(n, GROUPS[2], r['qty'], r['where'])
    for r in rows('mini/stand', 'fasteners.csv'):
        n = norm(r['kind'], r['size'], r['length_mm'])
        if n is None: other.append(('stand', r['kind'], ' x '.join(v for v in (r['size'], r['length_mm']) if v and v != '-'), r['qty'], r['where'])); continue
        add(n, GROUPS[4], r['qty'], r['where'])
    for r in rows('mini/leader', 'fasteners.csv'):
        n = norm(r['item'], r['size'], r['length_mm'])
        if n is None: other.append(('leader', r['item'], r['size'], r['total_two_arms'], r['where'])); continue
        add(n, GROUPS[3], r['total_two_arms'], r['where'])
    return F, other


# Where each fastener comes from (status). M3 x 6 come in the servo boxes (user 2026-12-17).
FSTATUS = {'sh M3x6': 'have (servo boxes): count them', 'ins M3': 'have (kit): count, buy a 100 pack if < 200',
           'st M2x6': 'check (servo boxes have some), else buy', 'ins M5': 'buy'}


# ---------------------------------------------------------------- bought parts (by hand)
# (group, item, qty, status, note)
PARTS = [
    # servos + motion
    ('robot arms (x 2)', 'Feetech STS3215 C001 servo (7.4 V, 1.9 N m)', 14, 'have', '7 per arm (shoulder pitch in the torso block)'),
    ('robot arms (x 2)', '6808-2RS bearing 40 x 52 x 7', 12, 'have (16)', '2 shoulder pitch, 2 shoulder roll, 2 elbow per arm; 4 spare'),
    ('robot arms (x 2)', '3-pin servo cable, 30 cm', 4, 'buy', 'the 2 hops through the hollow hubs per arm; every other hop = the stock 20 cm cable'),
    ('robot arms (x 2)', 'HD USB Camera, 32 x 32 mm board (~87 deg lens)', 2, 'check (need 2)', 'wrist cameras; the calibrated one + one more of the same model'),
    ('robot arms (x 2)', 'USB cable for the wrist camera, >= 1 m, thin (~3 mm)', 2, 'check', 'runs with the servo cables to the torso hub'),
    ('robot arms (x 2)', 'rubber pad 12 x 16 x 1.5 mm', 4, 'buy', 'finger pads (cut from a sheet)'),
    ('head', 'Feetech STS3215 C046 (pan) + C044 (tilt)', 2, 'have', 'low-gear versions; IDs 8 / 9 on the head board'),
    ('head', 'Orbbec Gemini 2 depth camera', 1, 'have', ''),
    ('head', '90 deg USB-C cable (plug pointing down at the camera)', 1, 'buy', 'a straight plug hits the column when the head turns'),
    # electronics + power
    ('torso', 'Waveshare Bus Servo Adapter (A)', 3, 'check', 'one per arm + one for the head (separate buses)'),
    ('torso', 'Mean Well GST60A07-P1J, 7.5 V 6 A, 5.5 x 2.1 mm plug', 2, 'buy', 'one per arm board (one arm can draw ~6 A)'),
    ('torso', '5 V DC adapter, >= 2 A, 5.5 x 2.1 mm plug', 1, 'buy', 'head servo board'),
    ('torso', '90 deg USB-C cable (board end)', 2, 'buy', 'arm servo boards (plug points down into the channel)'),
    ('torso', 'short USB-C cable (~30 cm)', 1, 'buy', 'head servo board -> USB hub'),
    ('torso', '90 deg 5.5 x 2.1 mm DC adapter, male -> female', 2, 'buy', 'arm boards'),
    ('torso', 'USB 3 hub, 4 ports, with its own power input, <= 80 x 25 x 12 mm', 1, 'buy',
     '2 wrist cameras + Gemini 2 + head board; powered, the Gemini 2 may drop out on a passive hub'),
    ('torso', 'double-sided foam tape', 1, 'check', 'USB hub on the torso floor'),
    ('torso', 'C-Beam XLarge 1000 mm linear actuator (lift)', 1, 'have', 'carriage plate holds the torso; measure its M5 hole spacing (see CAD/mini/torso)'),
    # filament (filled in from the print lists below)
]

# Later, when the mini stands on its lift / base (not needed for the bench build). Listed so nothing is forgotten.
LATER = [
    ('drag chain 15 x 30 mm, ~0.7 m', 'lift cable (24 V + one USB) beside the column; bracket is printed (torso part 04)'),
    ('lift stepper driver + 24 V supply / battery', 'the C-Beam NEMA 23 (not designed for the mini yet)'),
    ('foot / base for the lift column', 'fixed foot or the EasyMech chassis: someone else\'s scope'),
    ('Jetson (or the PC)', 'runs the policy; the bench build uses the PC'),
]


def filament():
    """grams per material over all four print lists (PLA+ ~0.78 g/cm3 with 4 walls / 15 %, PETG gears 100 % 1.27,
    TPU 1.2): rough, weigh one part to correct."""
    rho = {'PLA+': 0.78, 'PETG': 1.27, 'TPU': 1.2}
    g = {m: 0.0 for m in rho}
    for r in rows('mini/arm', 'print_list.csv'):
        sub = r['file'].split('/')[1]
        m = 'PETG' if sub == 'gears' else ('TPU' if r['part'].startswith('finray') else 'PLA+')
        g[m] += float(r['volume_cm3']) * int(r['qty_two_arms']) * rho[m]
    for sub in ('mini/torso', 'mini/head', 'mini/leader'):
        for r in rows(sub, 'print_list.csv'):
            v = r.get('volume_cm3') or ''
            m = r.get('material', 'PLA+').strip() or 'PLA+'
            m = 'PLA+' if m.startswith('PLA') else m
            if v: g[m] += float(v) * int(r['qty']) * rho[m]
            elif r.get('grams'): g[m] += float(r['grams']) * int(r['qty'])
            elif r['part'] == 'waveshare_plate': g[m] += 8.0 * int(r['qty'])
    return g


def main():
    F, other = fasteners()
    g = filament()
    out = []
    W = out.append
    W('# Mini robot: bill of materials')
    W('')
    W('Everything to build the mini robot (two arms, torso, head) and its leader station. Made by `robots/mini/export/make_bom.py`')
    W('from the `fasteners.csv` / `print_list.csv` files in `CAD/mini_*`: run it again after a CAD change.')
    W('Status: **have** = you said you have it, **buy** = order it, **check** = not confirmed, count what you have.')
    W('A spreadsheet version is in `bom.csv`.')
    W('')
    W('## 1. Bought parts')
    W('')
    W('| Item | Qty | For | Status | Note |')
    W('|---|---|---|---|---|')
    for grp, item, q, st, note in PARTS:
        W(f'| {item} | {q} | {grp} | {st} | {note} |')
    W('')
    W('## 2. Leader station electronics and parts')
    W('')
    W('| Item | Qty | Status | Where |')
    W('|---|---|---|---|')
    for src, item, size, q, where in other:
        if src != 'leader': continue
        st = 'measure first' if 'ESTIMATED' in size else 'buy'
        if 'magnet' in item: st = 'buy separately (6 mm dia x 2.5 mm, DIAMETRIC: N-S across the disc, not axial)'
        W(f'| {item}{" (" + size + ")" if size and size not in "-" else ""} | {q} | {st} | {where} |')
    W('')
    W('## 2b. Lift bench stand (`CAD/mini/stand`)')
    W('')
    W('| Item | Qty | Status | Where |')
    W('|---|---|---|---|')
    for src, item, size, q, where in other:
        if src == 'stand':
            st = 'buy locally, cut by the shop' if 'plywood' in item else 'buy (confirmed)' if 'steel L' in item else 'buy'
            W(f'| {item}{" (" + size + ")" if size and size not in "-" else ""} | {q} | {st} | {where} |')
    W('')
    W('## 3. Screws, inserts, nuts')
    W('')
    W('| Fastener | Arms | Torso | Head | Leader | Stand | **Total** | Status |')
    W('|---|---|---|---|---|---|---|---|')
    order = sorted(F, key=lambda k: (k.split()[0] != 'ins', k.split()[0], [float(x) if x.replace('.', '').isdigit() else 0 for x in re.findall(r'[\d.]+', k)]))
    for k in order:
        label, q, _ = F[k]
        tot = sum(q.values())
        if tot == 0: continue
        cells = ' | '.join(str(q[gg] or '') for gg in GROUPS)
        W(f'| {label} | {cells} | **{tot}** | {FSTATUS.get(k, "buy")} |')
    W('')
    W('Buy about 10 % extra of every screw and insert (they get lost or strip). Where each one goes: the `where` column of')
    W('each `fasteners.csv`.')
    W('')
    W('## 3b. Optional: static head (`CAD/mini/head_static`, instead of the pan / tilt head)')
    W('')
    W('Only if you build the static head (page 4b). It reuses the head\'s camera fork and camera; the pan / tilt servos stay unused.')
    W('')
    W('| Item | Qty | Status | Where |')
    W('|---|---|---|---|')
    static = rows('mini/head_static', 'fasteners.csv')
    for r in static:
        if r['kind'].startswith('('): continue
        item = ' '.join(v for v in (r['size'], 'x ' + r['length_mm'] if r['length_mm'] else '', r['kind']) if v)
        st = 'have (servo kit screws)' if 'servo case' in r['kind'] else 'have'     # user 2026-12-30: has inserts, M3 x 10 / 12, M2 x 16
        W(f"| {item} | {r['qty']} | {st} | {r['where']} |")
    for r in rows('mini/head_static', 'print_list.csv'):
        W(f"| print {r['file']} | {r['qty']} | print | {r['note']} (~{r['grams']} g PLA+) |")
    W('')
    W('## 4. Filament (rough)')
    W('')
    W('| Material | Grams | Used for |')
    W('|---|---|---|')
    W(f'| PLA+ | ~{g["PLA+"]:.0f} | everything that is not a gear or a fingertip (robot, torso, head, leader) |')
    W(f'| PETG | ~{g["PETG"]:.0f} | every gear, pinion and gear sector (100 % infill) |')
    W(f'| TPU 95A | ~{g["TPU"]:.0f} | the 4 Fin Ray fingertips |')
    W('')
    W('PLA+ at 4 walls / 15 % cubic, so the real weight can be off by ±30 %: weigh one printed part to correct.')
    W('')
    W('## 5. Later (robot on its lift / base, not needed on the bench)')
    W('')
    for item, note in LATER:
        W(f'- {item}: {note}.')
    W('')
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, 'bom.md'), 'w') as f: f.write('\n'.join(out))
    with open(os.path.join(OUT, 'bom.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['section', 'item', 'qty', 'for', 'status', 'note'])
        for grp, item, q, st, note in PARTS: w.writerow(['bought', item, q, grp, st, note])
        for src, item, size, q, where in other:
            if src in ('leader', 'stand'): w.writerow([src, f'{item} {size}'.strip(), q, src, '', where])
        for r in rows('mini/head_static', 'fasteners.csv'):
            if not r['kind'].startswith('('):
                w.writerow(['static head (optional)', f"{r['size']} {r['kind']} {r['length_mm']}".strip(), r['qty'], 'static head', 'have', r['where']])
        for k in order:
            label, q, wh = F[k]
            if sum(q.values()): w.writerow(['fastener', label, sum(q.values()), ', '.join(f'{gg} {q[gg]}' for gg in GROUPS if q[gg]), FSTATUS.get(k, 'buy'), ''])
        for m, v in g.items(): w.writerow(['filament', m, round(v), 'all', '', 'grams, rough'])
    print('\n'.join(out))


if __name__ == '__main__':
    main()
