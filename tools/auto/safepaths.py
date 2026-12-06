"""
Exact-footprint path optimizer (Dec 5, second version).

Why: pathopt.py checked collisions with a bounding box at every 3rd sample and had no FLOWERS. An
exact re-check found GARDEN_TO_TOP passing 0.10 in from the hive frame leg, less than Pedro's own
tracking error. This version checks the real 18x18 robot square (rotated to its heading) at 300
points per leg, against:
  - the red hive frame leg  x 46-48.6, y 50-91.4             keep >= LEG_MARGIN
  - FLOWERS as 6.7 x 5 in boxes off the wall (depth not given in the manual text, 5 in assumed)
      left   x 0-5,      y 43.65-50.35                      keep >= FLOWER_MARGIN
      top    x 43.4-50.1, y 139-144                          keep >= FLOWER_MARGIN
  - the walls and the center line x = 72 (red side)          keep >= WALL_MARGIN away from the ends
Time model and limits are pathopt.leg_time (60 in/s^2 accel/brake, wheel-speed sharing).
Run: python3 safepaths.py   -> prints every leg's time and clearances, writes safe_legs.json
"""
import math, json, numpy as np, pathopt as po
from scipy.optimize import minimize
from shapely.geometry import Polygon, box

po.A_MAX = po.D_MAX = 60.0; po.A_LAT = 70.0

def bez_any(P, n=120):
    """Bezier of any degree (Pedro's Paths.curve(Pose...) is a general BezierCurve)."""
    P = np.asarray(P, float); m = len(P) - 1
    t = np.linspace(0, 1, n)[:, None]
    from math import comb
    return sum(comb(m, i) * (1 - t) ** (m - i) * t ** i * P[i] for i in range(m + 1))
po.bez = bez_any
LEG = box(46, 50, 48.6, 91.4)
# no driving under our hive (falling balls, G409; the opposing robot mirrors us at x ~ 81): block the
# whole space between our frame leg and the center line (the wall check keeps 1.5 in off x = 72)
UNDER_HIVE = box(48.6, 50, 72, 91.4)

# CHANGED Dec 6: from the manual instead of an estimate. Figure 9-12: the FLOWER reaches ~4.3 in out from the wall
# (2.40 + 1.89 in) and is ~5.9 in wide along it. Figure 9-2: the left flower is centered on the 48 in seam (y 48) and the
# top flower on seam W (x 48). Was box(0, 43.65, 5, 50.35) and box(43.4, 139, 50.1, 144).
FLOWERS = [box(0, 45.05, 4.3, 50.95), box(45.05, 139.7, 50.95, 144)]
FIELD = box(0, 0, 72, 144)
LEG_MARGIN, FLOWER_MARGIN, WALL_MARGIN = 4.0, 2.0, 1.5
rad = math.radians

START_UP = (56.0, 9.0623, rad(90)); START_DOWN = (62.5, 135.0, rad(270))
S1 = (56.8498, 28.9887, rad(90)); S2 = (57.2592, 112.4669, rad(270))
GARDEN = (11.2818, 11.0146, rad(270)); PARK = (10.5668, 115.9821, rad(180))

def squares(P, h0, h1, n=300):
    pts = po.bez(np.array(P, float), n)
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]); L = s[-1]
    dh = po.wrap(h1 - h0)
    out = []
    for (x, y), t in zip(pts, s):
        h = h0 + dh * t / L; c, sn = math.cos(h), math.sin(h)
        out.append((t / L, Polygon([(x + c*dx - sn*dy, y + sn*dx + c*dy) for dx, dy in ((-9, -9), (9, -9), (9, 9), (-9, 9))])))
    return out

def clear(P, h0, h1, n=300):
    """(leg, flower, wall) clearance in inches; negative = overlap area. Wall ignores the first/last 12%
    of the leg, because starts touch the wall on purpose and pickups end near it."""
    lc = fc = wc = 1e9
    for frac, sq in squares(P, h0, h1, n):
        for obs in (LEG, UNDER_HIVE):
            lc = min(lc, sq.distance(obs) if not sq.intersects(obs) else -sq.intersection(obs).area)
        for f in FLOWERS:
            fc = min(fc, sq.distance(f) if not sq.intersects(f) else -sq.intersection(f).area)
        if 0.12 < frac < 0.88:
            wc = min(wc, FIELD.exterior.distance(sq) if FIELD.contains(sq) else -sq.difference(FIELD).area)
    return lc, fc, wc

def cost(P, h0, h1):
    t, _, _ = po.leg_time(np.array(P, float), h0, h1)
    lc, fc, wc = clear(P, h0, h1, n=120)
    pen = max(0, LEG_MARGIN - lc) + max(0, FLOWER_MARGIN - fc) + max(0, WALL_MARGIN - wc)
    return t + 12.0 * pen, t

def optimize_n(a, b, turn, k, seed=0, inits=()):
    """k inner control points (degree k+1 Bezier)."""
    h1 = b[2] if turn else a[2]
    A, B = np.array(a[:2]), np.array(b[:2])
    build = lambda x: [A] + [x[2*i:2*i+2] for i in range(k)] + [B]
    rng = np.random.default_rng(seed)
    starts = [np.ravel(i) for i in inits] + [np.ravel([A + (B - A) * (j + 1) / (k + 1) + rng.normal(0, 15, 2) for j in range(k)]) for _ in range(16)]
    best = None
    for x0 in starts:
        r = minimize(lambda x: cost(build(x), a[2], h1)[0], np.array(x0, float), method='Nelder-Mead',
                     options=dict(maxiter=4000, xatol=0.05, fatol=1e-4))
        if best is None or r.fun < best.fun: best = r
    for _ in range(3):
        best = minimize(lambda x: cost(build(x), a[2], h1)[0], best.x, method='Nelder-Mead',
                        options=dict(maxiter=4000, xatol=0.02, fatol=1e-5))
    P = build(best.x)
    t, _, _ = po.leg_time(np.array(P, float), a[2], h1)
    return [np.round(p, 2).tolist() for p in P[1:-1]], t, clear(P, a[2], h1, 500)

def optimize(a, b, turn, init_ctrl, approach_dir=None, seed=0):
    h1 = b[2] if turn else a[2]
    A, B = np.array(a[:2]), np.array(b[:2])
    def build(x):
        c1 = x[:2]; c2 = x[2:4]
        if approach_dir is not None:      # straight approach into the pickup (intake first)
            d = np.array([math.cos(approach_dir), math.sin(approach_dir)])
            c2 = B - d * (po.APPROACH + abs(x[3]))
        return [A, c1, c2, B]
    rng = np.random.default_rng(seed)
    inits = [np.r_[init_ctrl[0], init_ctrl[1]]] + [np.r_[A + (B - A) * rng.uniform(.1, .5) + rng.normal(0, 18, 2),
                                                        A + (B - A) * rng.uniform(.5, .9) + rng.normal(0, 18, 2)] for _ in range(20)]
    best = None
    for x0 in inits:
        x0 = np.array(x0, float)
        if approach_dir is not None: x0[3] = 6.0
        r = minimize(lambda x: cost(build(x), a[2], h1)[0], x0, method='Nelder-Mead',
                     options=dict(maxiter=3000, xatol=0.05, fatol=1e-4))
        if best is None or r.fun < best.fun: best = r
    for _ in range(3):   # restart from the best point: Nelder-Mead often stalls early
        best = minimize(lambda x: cost(build(x), a[2], h1)[0], best.x, method='Nelder-Mead',
                        options=dict(maxiter=3000, xatol=0.02, fatol=1e-5))
    P = build(best.x)
    t, _, _ = po.leg_time(np.array(P, float), a[2], h1)
    return [np.round(P[1], 2).tolist(), np.round(P[2], 2).tolist()], t, clear(P, a[2], h1)

# name: (from, to, turn along the way?, current control points, pickup approach heading or None)
LEGS = {
    'UP_TO_BOTTOM':     (START_UP, S1, True,  [(56.6, 15.7), (56.7, 22.3)], None),
    'DOWN_TO_TOP':      (START_DOWN, S2, False, [(60.98, 134.93), (60.71, 133.31)], None),
    'DOWN_TO_BOTTOM':   (START_DOWN, S1, True,  [(16.6, 103.78), (6.81, 29.25)], None),
    'BOTTOM_TO_GARDEN': (S1, GARDEN, True,      [(57.17, 29.05), (11.28, 17.01)], GARDEN[2]),
    'GARDEN_TO_TOP':    (GARDEN, S2, False,     [(48.38, 31.76), (3.91, 98.45)], None),
    'TOP_TO_PARK':      (S2, PARK, True,        [(34.01, 112.61), (48.82, 123.18)], None),
    'BOTTOM_TO_PARK':   (S1, PARK, True,        [(21.62, 21.48), (12.79, 100.52)], None),
    'TOP_TO_GARDEN':    (S2, GARDEN, True,      [(19.8, 108.42), (11.28, 23.47)], GARDEN[2]),
}

if __name__ == '__main__':
    result = {}
    for name, (a, b, turn, ctrl, ad) in LEGS.items():
        h1 = b[2] if turn else a[2]
        P0 = [a[:2], ctrl[0], ctrl[1], b[:2]]
        t0, _, _ = po.leg_time(np.array(P0, float), a[2], h1)
        c0 = clear(P0, a[2], h1)
        ok = c0[0] >= LEG_MARGIN and c0[1] >= FLOWER_MARGIN and c0[2] >= WALL_MARGIN
        if ok:
            new, t, c = ctrl, t0, c0
        else:
            new, t, c = optimize(a, b, turn, ctrl, ad, seed=len(result))
        result[name] = dict(ctrl=[list(map(float, p)) for p in new], t=round(t, 2), leg=round(c[0], 2),
                            flower=round(c[1], 2), wall=round(c[2], 2), changed=not ok, old_t=round(t0, 2),
                            old_clear=[round(v, 2) for v in c0])
        r = result[name]
        print(f"{name:17s} {'NEW ' if r['changed'] else 'kept'} t={r['t']:.2f}s (was {r['old_t']:.2f})  "
              f"leg {r['leg']:5.2f}  flower {r['flower']:5.2f}  wall {r['wall']:5.2f}   was {r['old_clear']}  ctrl={r['ctrl']}")
    json.dump(result, open('safe_legs.json', 'w'), indent=1)
