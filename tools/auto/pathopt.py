"""
Time-optimal, smooth auto path optimizer for FTC 14607 (BIOBUZZ, red).

Robot model (mecanum, 18x18 in):
  - wheel-speed limit:  |vx_r|/VF + |vy_r|/VS + |w|*R/VF <= 1   (robot frame; shares speed between
    driving and turning, so turning while driving is charged correctly)
  - tangential accel <= A_MAX, decel <= D_MAX  (the anti-jerk limits, also set in Pedro)
  - centripetal accel v^2*k <= A_LAT           (no sliding / no tipping in curves)
  - jerk limit J_MAX: each accel/decel phase costs an extra a/J (S-curve)
  - every stop (shot / pickup) costs SETTLE seconds; shots also SHOT_T, pickups INTAKE_T
Geometry:
  - robot is an 18x18 square at the path heading; it must stay inside the field (0..144), on the red
    side (x <= 72), and never touch the hive frame legs (x 46-48.6, y 50-91.4, from the visualizer).
  - pickups end with a straight approach of >= APPROACH in along the intake direction (front = intake,
    from the CAD + the team's tested RedUpAuto headings).
  - shot spots: same range to the cell as the team's tested spots, the robot faces the cell center,
    and the spot may rotate +-PHI_MAX around the cell's outward axis.
Decision variables: 2 Bezier control points per leg (cubic), + the two shot-spot angles.
"""
import math, itertools, json, sys
import numpy as np
from scipy.optimize import minimize

VF, VS = 60.8, 51.8          # Pedro max forward / strafe in/s (team's tuned Constants)
R = 13.0                     # in, wheel lever arm for turning share
A_MAX, D_MAX, A_LAT, J_MAX = 90.0, 70.0, 70.0, 900.0
SETTLE, SHOT_T, INTAKE_T = 0.15, 0.20, 0.50
APPROACH = 6.0
PHI_MAX = math.radians(25)
HALF = 9.0
LEG = (46.0, 48.6, 50.0, 91.4)
MARGIN = 1.0

def rad(d): return math.radians(d)
BOTTOM_CELL = np.array([59.25, 56.6]); TOP_CELL = np.array([59.25, 87.4])
R1 = np.hypot(56.85 - 59.25, 28.99 - 56.6)      # team's tested range, bottom cell
R2 = np.hypot(57.26 - 59.25, 112.47 - 87.4)     # team's tested range, top cell
START = (56.0, 9.06, rad(90))
GARDEN = (11.28, 11.01, rad(270)); LFLOWER = (12.23, 48.34, rad(180)); TFLOWER = (45.67, 129.88, rad(90))
PARK = (10.57, 115.98, rad(180))

def shot_pose(cell, rng, outward, phi):
    ang = outward + phi
    p = cell + rng * np.array([math.cos(ang), math.sin(ang)])
    h = math.atan2(cell[1] - p[1], cell[0] - p[0])
    return (p[0], p[1], h)

def bez(P, n=120):
    t = np.linspace(0, 1, n)[:, None]
    pts = ((1-t)**3)*P[0] + 3*((1-t)**2)*t*P[1] + 3*(1-t)*t*t*P[2] + (t**3)*P[3]
    return pts

def wrap(a): return (a + math.pi) % (2*math.pi) - math.pi

def collide_cost(pts, heads):
    c = 0.0
    for (x, y), h in zip(pts[::3], heads[::3]):
        ch, sh = math.cos(h), math.sin(h)
        corners = [(x + ch*dx - sh*dy, y + sh*dx + ch*dy) for dx in (-HALF, HALF) for dy in (-HALF, HALF)]
        xs = [p[0] for p in corners]; ys = [p[1] for p in corners]
        c += max(0, -min(xs)) + max(0, max(xs) - 72) + max(0, -min(ys)) + max(0, max(ys) - 144)
        # square vs leg rectangle overlap (axis-aligned bounding of the rotated square: conservative)
        ox = min(max(xs), LEG[1] + MARGIN) - max(min(xs), LEG[0] - MARGIN)
        oy = min(max(ys), LEG[3] + MARGIN) - max(min(ys), LEG[2] - MARGIN)
        if ox > 0 and oy > 0: c += min(ox, oy)
    return c

def leg_time(P, h0, h1, detail=False):
    pts = bez(P)
    seg = np.diff(pts, axis=0); ds = np.hypot(seg[:, 0], seg[:, 1]); s = np.concatenate([[0], np.cumsum(ds)])
    L = s[-1]
    if L < 1e-6: return 0.0, 0.0, {}
    dh = wrap(h1 - h0)
    heads = h0 + dh * (s / L)                     # linear heading in arc length (Pedro .linear)
    tang = np.vstack([seg, seg[-1:]]); tnorm = np.hypot(tang[:, 0], tang[:, 1]) + 1e-9
    tx, ty = tang[:, 0]/tnorm, tang[:, 1]/tnorm
    # curvature
    d1 = np.gradient(pts, s, axis=0); d2 = np.gradient(d1, s, axis=0)
    k = np.abs(d1[:, 0]*d2[:, 1] - d1[:, 1]*d2[:, 0]) / (np.hypot(d1[:, 0], d1[:, 1])**3 + 1e-9)
    dhds = dh / L
    # per-point speed cap from wheel share: robot-frame direction
    rel = np.arctan2(ty, tx) - heads
    share = np.abs(np.cos(rel))/VF + np.abs(np.sin(rel))/VS + abs(dhds)*R/VF
    vcap = 1.0 / share
    vcap = np.minimum(vcap, np.sqrt(A_LAT / np.maximum(k, 1e-6)))
    v = vcap.copy(); v[0] = 0; v[-1] = 0
    for i in range(1, len(v)):        # forward (accel)
        v[i] = min(v[i], math.sqrt(v[i-1]**2 + 2*A_MAX*ds[i-1]))
    for i in range(len(v)-2, -1, -1): # backward (decel)
        v[i] = min(v[i], math.sqrt(v[i+1]**2 + 2*D_MAX*ds[i]))
    vavg = 0.5*(v[1:] + v[:-1])
    t = float(np.sum(ds / np.maximum(vavg, 0.5)))
    t += A_MAX/J_MAX + D_MAX/J_MAX                 # S-curve ends (start + stop)
    # pure-rotation floor (if the leg is short and the turn is big)
    t = max(t, abs(dh) / (VF / R) * 1.3 + 2*math.sqrt(abs(dh)/12.0))
    coll = collide_cost(pts, heads)
    info = dict(L=L, vmax=float(v.max()), kmax=float(k.max())) if detail else {}
    return t, coll, info

def leg_P(a, b, x, approach_dir=None):
    A = np.array(a[:2]); B = np.array(b[:2])
    c1 = np.array(x[:2]); c2 = np.array(x[2:4])
    if approach_dir is not None:                   # last segment = straight approach into the balls
        d = np.array([math.cos(approach_dir), math.sin(approach_dir)])
        c2 = B - d * (APPROACH + abs(x[3]))        # x[2] unused, x[3] = extra approach length
    return np.array([A, c1, c2, B])

def opt_leg(a, b, approach_dir=None, starts=6, seed=0):
    rng = np.random.default_rng(seed)
    A = np.array(a[:2]); B = np.array(b[:2])
    best = None
    def f(x):
        P = leg_P(a, b, x, approach_dir)
        t, c, _ = leg_time(P, a[2], b[2])
        return t + 5.0*c
    inits = [np.r_[A + (B-A)/3, A + 2*(B-A)/3]]
    for _ in range(starts):
        inits.append(np.r_[A + (B-A)*rng.uniform(0.1, 0.5) + rng.normal(0, 20, 2),
                           A + (B-A)*rng.uniform(0.5, 0.9) + rng.normal(0, 20, 2)])
    for x0 in inits:
        if approach_dir is not None: x0[3] = 6.0
        r = minimize(f, x0, method='Nelder-Mead', options=dict(maxiter=1500, xatol=0.05, fatol=1e-4))
        if best is None or r.fun < best.fun: best = r
    P = leg_P(a, b, best.x, approach_dir)
    t, c, info = leg_time(P, a[2], b[2], detail=True)
    return P, t, c, info

def plan(phi1, phi2, order=('G', 'FL', 'FT'), verbose=False, starts=6):
    S1 = shot_pose(BOTTOM_CELL, R1, rad(270), phi1)
    S2 = shot_pose(TOP_CELL, R2, rad(90), phi2)
    src = dict(G=GARDEN, FL=LFLOWER, FT=TFLOWER)
    legs = [(START, S1, None, 'shot')]
    cur = S1
    for o in order:
        legs.append((cur, src[o], src[o][2], 'pick')); legs.append((src[o], S2, None, 'shot')); cur = S2
    legs.append((cur, PARK, None, 'park'))
    total = 0; out = []
    for i, (a, b, ad, kind) in enumerate(legs):
        P, t, c, info = opt_leg(a, b, ad, starts=starts, seed=i)
        stop = SETTLE + (SHOT_T if kind == 'shot' else INTAKE_T if kind == 'pick' else 0)
        total += t + stop + 10*c
        out.append(dict(P=P.tolist(), h0=a[2], h1=b[2], t=t, coll=c, kind=kind, **info))
    return total, S1, S2, out

if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv) > 1 else 'full'
    best = None
    grid = np.radians([-25, -15, -5, 0, 5, 15, 25])
    for p1 in grid:
        for p2 in grid:
            tot, S1, S2, legs = plan(p1, p2, starts=2)
            if best is None or tot < best[0]: best = (tot, p1, p2)
    print('coarse best', round(best[0], 2), 'phi1', round(math.degrees(best[1])), 'phi2', round(math.degrees(best[2])))
    tot, S1, S2, legs = plan(best[1], best[2], starts=8)
    json.dump(dict(total=tot, S1=S1, S2=S2, legs=legs), open('/home/claude/auto/best_plan.json', 'w'))
    print('refined total', round(tot, 2))
    print('S1', [round(v, 2) for v in S1[:2]], round(math.degrees(S1[2]), 1), ' S2', [round(v, 2) for v in S2[:2]], round(math.degrees(S2[2]), 1))
    for l in legs:
        print(f"  {l['kind']:5s} t={l['t']:.2f}s L={l['L']:.0f}in vmax={l['vmax']:.0f} coll={l['coll']:.2f}  ctrl={np.round(l['P'][1],1).tolist()} {np.round(l['P'][2],1).tolist()}")
