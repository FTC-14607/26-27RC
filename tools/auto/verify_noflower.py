"""
Checks NoFlowerAutoBase.java exactly as written: reads its control points, then for every route
  - exact 18x18 footprint vs hive leg / under-hive / FLOWERS / walls / center line (both spin directions)
  - time with the 60 in/s^2 model, including settles, shots, the GARDEN sweep and the park
and writes one visualizer file per route (tools/auto/NoFlower_*.pp).
Run from tools/auto:  python3 verify_noflower.py
"""
import re, math, json, numpy as np, safepaths as sp, pathopt as po

JAVA = '../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos/NoFlowerAutoBase.java'
src = open(JAVA).read()
rad = math.radians

def arr(name):
    m = re.search(r'static final Pose\[\] ' + name + r' = \{(.*?)\};', src)
    return [(float(a), float(b)) for a, b in re.findall(r'redPose\(([-\d.]+), ([-\d.]+), 0\)', m.group(1))]
def num(name):
    return float(re.search(r'public static double ' + name + r' = ([\d.]+)', src).group(1))

START_UP = (56.0, 9.0623, rad(90)); START_DOWN = (62.5, 135.0, rad(270)); START_DOWN90 = (62.5, 135.0, rad(90))
S1, S2, GARDEN, PARK = sp.S1, sp.S2, sp.GARDEN, sp.PARK
LEGS = {  # name: (from, ctrl array name, to, turn)
    'UP_TO_S1': (START_UP, 'UP_TO_S1', S1, True),
    'DOWN_TO_S1': (START_DOWN90, 'DOWN_TO_S1', S1, False),
    'DOWN_TO_S2': (START_DOWN, 'DOWN_TO_S2', S2, False),
    'S1_TO_GARDEN': (S1, 'S1_TO_GARDEN', GARDEN, True),
    'S1_TO_S2': (S1, 'S1_TO_S2', S2, True),
    'S2_TO_GARDEN': (S2, 'S2_TO_GARDEN', GARDEN, True),
    'GARDEN_TO_S2': (GARDEN, 'GARDEN_TO_S2', S2, False),
    'S2_TO_PARK': (S2, 'S2_TO_PARK', PARK, True),
    'S1_TO_PARK': (S1, 'S1_TO_PARK', PARK, True),
}
real_wrap = po.wrap
def spin(sign, fn):
    po.wrap = lambda a: sign * math.pi if abs(abs(real_wrap(a)) - math.pi) < 1e-6 else real_wrap(a)
    try: return fn()
    finally: po.wrap = real_wrap

info = {}
print('leg               time   hive  flower  wall   (inches, worst of both spin directions)')
ok_all = True
for name, (a, cname, b, turn) in LEGS.items():
    P = [a[:2]] + arr(cname) + [b[:2]]; h1 = b[2] if turn else a[2]
    res = [spin(s, lambda: (sp.clear(P, a[2], h1, 500), po.leg_time(np.array(P, float), a[2], h1)[0])) for s in (1, -1)]
    c = [min(r[0][i] for r in res) for i in range(3)]; t = max(r[1] for r in res)
    good = c[0] >= 3.5 and c[1] >= 1.5 and c[2] >= 1.4
    ok_all &= good
    info[name] = dict(P=P, t=t, h0=a[2], h1=h1, a=a, b=b)
    print(f"{name:16s} {t:5.2f}s {c[0]:6.2f} {c[1]:6.2f} {c[2]:6.2f}  {'OK' if good else 'CHECK'}")

# GARDEN sweep moves (straight lines at heading 270): back out, slide, push in, return
back, slide = num('SWEEP_BACK_IN'), num('SWEEP_SLIDE_IN')
g = np.array(GARDEN[:2]); pts = [g, g + (0, back), g + (slide, back), g + (slide, 0), g]
sweep_t = 0; worst = 1e9
for p, q in zip(pts[:-1], pts[1:]):
    P = [p, p + (q - p) / 3, p + 2 * (q - p) / 3, q]
    sweep_t += po.leg_time(np.array(P, float), GARDEN[2], GARDEN[2])[0]
    for frac, sq in sp.squares(P, GARDEN[2], GARDEN[2], 60):
        out = sq.difference(sp.FIELD).area
        worst = min(worst, -out if out > 1e-6 else sp.FIELD.exterior.distance(sq))
print(f"garden sweep     {sweep_t:5.2f}s  closest wall {worst:.2f} in (0 = touching the GARDEN wall, which is the point)")
ok_all &= worst >= -1e-6

SETTLE, SHOT, SECOND = num('SETTLE_MAX_MS') / 1000 * 0.5, 0.20, 1.0
PICK = num('GARDEN_DWELL_MS') / 1000 + sweep_t + (num('SWEEP_DWELL_MS') + num('INTAKE_AFTER_MS')) / 1000
def run(steps):
    t = 0.0; log = []
    for k, x in steps:
        if k == 'leg': t += info[x]['t']; log.append((t, x))
        elif k == 'shot': t += SETTLE + SHOT; log.append((t, 'shot'))
        elif k == 'shot2': t += SETTLE + SHOT + SECOND; log.append((t, 'shot + reload + shot'))
        elif k == 'garden': t += PICK; log.append((t, 'garden dwell + sweep'))
        elif k == 'until': t = max(t, x); log.append((t, f'wait for partner tip ({x:.0f} s)'))
    return t, log
PT = num('PARTNER_TIP_SECONDS')
routes = {
    'UP solo (4 fit)':          [('leg', 'UP_TO_S1'), ('shot', 0), ('leg', 'S1_TO_GARDEN'), ('garden', 0), ('leg', 'GARDEN_TO_S2'), ('shot', 0), ('leg', 'S2_TO_PARK')],
    'UP solo (3 fit)':          [('leg', 'UP_TO_S1'), ('shot', 0), ('leg', 'S1_TO_S2'), ('shot', 0), ('leg', 'S2_TO_GARDEN'), ('garden', 0), ('leg', 'GARDEN_TO_S2'), ('shot2', 0), ('leg', 'S2_TO_PARK')],
    'UP leave garden / SAFE':   [('leg', 'UP_TO_S1'), ('shot', 0), ('leg', 'S1_TO_PARK')],
    'DOWN solo (4 fit)':        [('leg', 'DOWN_TO_S1'), ('shot', 0), ('leg', 'S1_TO_GARDEN'), ('garden', 0), ('leg', 'GARDEN_TO_S2'), ('shot', 0), ('leg', 'S2_TO_PARK')],
    'DOWN solo (3 fit)':        [('leg', 'DOWN_TO_S1'), ('shot', 0), ('leg', 'S1_TO_S2'), ('shot', 0), ('leg', 'S2_TO_GARDEN'), ('garden', 0), ('leg', 'GARDEN_TO_S2'), ('shot2', 0), ('leg', 'S2_TO_PARK')],
    'DOWN partner (4 fit)':     [('leg', 'DOWN_TO_S2'), ('until', PT), ('shot', 0), ('leg', 'S2_TO_GARDEN'), ('garden', 0), ('leg', 'GARDEN_TO_S2'), ('shot', 0), ('leg', 'S2_TO_PARK')],
    'DOWN partner (3 fit)':     [('leg', 'DOWN_TO_S2'), ('until', PT), ('shot2', 0), ('leg', 'S2_TO_GARDEN'), ('garden', 0), ('leg', 'GARDEN_TO_S2'), ('shot2', 0), ('leg', 'S2_TO_PARK')],
    'DOWN partner, no garden':  [('leg', 'DOWN_TO_S2'), ('until', PT), ('shot', 0), ('leg', 'S2_TO_PARK')],
}
deadline = num('PARK_DEADLINE')
print()
for name, steps in routes.items():
    T, log = run(steps)
    flag = 'OK' if T <= deadline else 'OVER PARK DEADLINE'
    ok_all &= T <= deadline
    print(f"{name:26s} done at {T:5.1f} s  (park deadline {deadline:.0f} s, buzzer 30 s)  {flag}")
print('\nALL CHECKS PASS' if ok_all else '\nSOMETHING NEEDS A LOOK')

def pp(fname, start, seq):
    lines, sequence = [], []
    for i, (leg, wait_ms, wait_name) in enumerate(seq):
        v = info[leg]; b = v['b']
        lid = f'nf-{i}'
        lines.append(dict(id=lid, name=f'{i+1} {leg}', color='#dc2626', kind='atomic', locked=False,
                          endPoint=dict(x=round(b[0], 2), y=round(b[1], 2)),
                          controlPoints=[dict(x=round(p[0], 2), y=round(p[1], 2)) for p in v['P'][1:-1]],
                          heading=dict(type='linear', startDeg=round(math.degrees(v['h0'])) % 360, endDeg=round(math.degrees(v['h1'])) % 360),
                          waitBeforeMs=0, waitBeforeName='', waitAfterMs=wait_ms, waitAfterName=wait_name))
        sequence.append(dict(kind='path', lineId=lid))
    json.dump(dict(version='2.0.0', startPoint=dict(x=start[0], y=start[1], headingDeg=round(math.degrees(start[2])), locked=False),
                   lines=lines, shapes=[], sequence=sequence, fieldPoints=[],
                   robot=dict(rLength=18, rWidth=18, forwardVelocity=60.8, strafeVelocity=51.8, aVelocity=math.pi,
                              maxAcceleration=60, maxDeceleration=60, kFriction=0.1, safetyMargin=1,
                              drivetrainOffsetX=0, drivetrainOffsetY=0)), open(fname, 'w'), indent=1)
G = int((PICK) * 1000)
pp('NoFlower_UP_solo.pp', START_UP, [('UP_TO_S1', 400, 'SHOOT'), ('S1_TO_GARDEN', G, 'INTAKE + SWEEP'), ('GARDEN_TO_S2', 400, 'SHOOT'), ('S2_TO_PARK', 0, '')])
pp('NoFlower_UP_leave_garden.pp', START_UP, [('UP_TO_S1', 400, 'SHOOT'), ('S1_TO_PARK', 0, '')])
pp('NoFlower_DOWN_solo.pp', START_DOWN90, [('DOWN_TO_S1', 400, 'SHOOT'), ('S1_TO_GARDEN', G, 'INTAKE + SWEEP'), ('GARDEN_TO_S2', 400, 'SHOOT'), ('S2_TO_PARK', 0, '')])
pp('NoFlower_DOWN_partner.pp', START_DOWN, [('DOWN_TO_S2', 2600, 'WAIT FOR PARTNER TIP + SHOOT'), ('S2_TO_GARDEN', G, 'INTAKE + SWEEP'), ('GARDEN_TO_S2', 400, 'SHOOT'), ('S2_TO_PARK', 0, '')])
pp('NoFlower_UP_solo_3fit.pp', START_UP, [('UP_TO_S1', 400, 'SHOOT'), ('S1_TO_S2', 400, 'SHOOT LEFTOVER'), ('S2_TO_GARDEN', G, 'INTAKE + SWEEP'), ('GARDEN_TO_S2', 1400, 'SHOOT x2'), ('S2_TO_PARK', 0, '')])
