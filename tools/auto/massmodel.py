# 14607 field robot mass / CG model (CAD: "Chassis v0.22", copy "Claude mass analysis copy")
# Frame from the CAD: X = robot length (intake at low X), Y = side to side (centerline y=-8.6), Z = up, ground z~0.1
# Wheel contact: X = 5.4 and 14.1 in, Y = -1.1 and -16.2 in (from the Wheel Core occurrences)
import math
G = 386.09
items = []   # (name, grams, (x,y,z) in, source)
def add(n, g, p, src): items.append((n, g, p, src))

# Onshape: every part with a material assigned (goBILDA COTS etc.), summed in the browser
add('Onshape parts with material (goBILDA COTS, wheels, hardware)', 3530, (6.77, -8.52, 4.32), 'Onshape mass properties')
# 8 x goBILDA 5203 312rpm: 437 g published; Onshape already counts motor can+sleeve+shaft = 214 g -> add the gearbox rest
for p in [(4.3,-11.0,9.1),(8.8,-11.0,1.6),(1.3,-15.1,9.7),(10.7,-11.0,1.6),(10.7,-6.3,1.6),(8.8,-6.3,1.6),(4.3,-6.3,9.1),(1.3,-2.2,9.7)]:
    add('5203 gearbox remainder', 437-214, p, 'goBILDA 437 g/motor')
# Delrin plates: SendCutSend Delrin 150 0.270 in, density 1.41 g/cc (CAD volume)
DELRIN = 1.41
for y in (-0.1, -17.1):
    add('Inner Plate (Delrin)', 674.2*DELRIN, (8.1, y, 6.1), 'CAD volume x 1.41')
for y in (0.5, -17.7):
    add('Outer Plate (Delrin)', 736.5*DELRIN, (8.1, y, 6.1), 'CAD volume x 1.41 (position = inner plate, just outboard)')
add('Pinpoint', 40, (15.3,-8.6,10.5), 'goBILDA 40 g')
for y in (-1.6, -17.7): add('4-bar odometry pod', 84, (15.2, y if y>-9 else -17.0, 0.5), 'goBILDA 84 g')
add('goRAIL 240mm x2', 256, (8.1,-8.6,8.0), 'goBILDA 128 g each, POSITION GUESSED')
add('Sonic hubs (2nd set) x5', 70, (8.0,-8.6,3.5), 'goBILDA 14 g')

import sys
INFILL = float(sys.argv[1]) if len(sys.argv) > 1 else 0.20
PLA = 1.24   # PLA 1.24 / PETG 1.27 g/cc: 2% apart, so the material barely matters. Infill does.
def printed(vol_cc, dims):
    a, b, c = sorted(dims)
    shell = min(1.0, 0.094 * (1/a + 1/b + 1/c))       # ~1.2 mm walls / top / bottom on every face
    return vol_cc * PLA * (shell + (1 - shell) * INFILL)
for n, vol, dims, p in [
    ('A Backstop', 1778.6, (9.5,7.2,3.6), (14.3,-10.3,5.4)), ('B Backstop', 622.2, (7.2,3.6,3.1), (14.3,-5.1,6.6)),
    ('C Ramp', 377.8, (6.2,5.2,4.6), (6.4,-10.9,2.6)),
    ('D spacer', 23.2, (2.8,1.3,1.3), (9.8,-1.7,10.4)), ('E spacer', 23.2, (2.8,1.3,1.3), (9.8,-15.6,10.4)),
    ('F rod', 21.9, (12.4,0.4,0.3), (6.3,-8.6,9.1)), ('F rod', 21.9, (12.4,0.4,0.3), (12.0,-8.6,2.9)), ('F rod', 21.9, (12.4,0.4,0.3), (9.5,-8.6,4.4)),
    ('G hub', 5.2, (1.0,0.9,0.9), (10.4,-15.4,3.9)), ('K hub', 5.2, (1.0,0.9,0.9), (10.4,-1.8,3.9)),
    ('H hub', 8.6, (1.3,1.3,1.0), (7.7,-15.4,5.9)), ('L hub', 8.6, (1.3,1.3,1.0), (7.7,-1.8,5.9)),
    ('I arm hub', 13.0, (2.6,1.3,1.0), (4.9,-15.4,7.5)), ('N arm hub', 13.0, (2.6,1.3,1.0), (4.9,-1.8,7.5)),
    ('J catapult arm plate', 73.9, (9.0,7.4,0.2), (8.0,-14.8,6.2)), ('M catapult arm plate', 73.9, (9.0,7.4,0.2), (8.0,-2.4,6.2))]:
    add(n + ' (printed)', printed(vol, dims), p, f'printed, {int(INFILL*100)}% infill')
# SWYFT intake wheels (SR-INTAKEWHEEL-35 / -45, 7mm hex): TPE 30A over a core, no published weight -> CAD volume x 1.1 g/cc
add('SWYFT 3.5in intake wheels x4', 4*(30.0*1.10 + 3.0*1.05), (1.4,-8.6,1.6), 'CAD volume x TPE 1.1 g/cc')
add('SWYFT 4.5in intake wheels x7', 7*(48.0*1.10 + 3.0*1.05), (1.4,-8.6,5.0), 'CAD volume x TPE 1.1 g/cc')
# not in the CAD
add('REV 12V Slim Battery', 567, (3.5,-8.6,6.5), 'REV 567 g, under the catapult motors (Jarjis, Dec 5)')
add('Control Hub', 200, (9.75,-8.6,11.0), 'NOT PUBLISHED, estimate; position guessed (top)')
add('Expansion Hub', 190, (9.75,-8.6,11.0), 'NOT PUBLISHED, estimate; position guessed (top)')
add('Wiring / connectors', 150, (9.75,-8.6,8.0), 'estimate')

M = sum(g for _,g,_,_ in items)
cg = [sum(g*p[k] for _,g,p,_ in items)/M for k in range(3)]
h = cg[2]
print(f"Total mass: {M/1000:.2f} kg = {M/453.6:.1f} lb")
print(f"CG: x {cg[0]:.2f}  y {cg[1]:.2f}  z (height) {h:.2f} in")
XF, XB, YL, YR = 5.4, 14.1, -1.1, -16.2
tipF = G*(cg[0]-XF)/h; tipB = G*(XB-cg[0])/h; tipS = G*min(cg[1]-YR, YL-cg[1])/h
print(f"Tipping starts at: braking toward intake side {tipF:.0f} in/s^2 ({tipF/G:.2f} g), other way {tipB:.0f} ({tipB/G:.2f} g), sideways {tipS:.0f} ({tipS/G:.2f} g)")
mu = 0.55   # mecanum rollers on foam tiles, conservative
print(f"Wheel slip limit ~{mu*G:.0f} in/s^2 ({mu:.2f} g)")
lim = min(tipF, tipB, tipS)
print(f"Smooth limit (35% of tip/slip, no visible pitch): accel/decel {0.35*min(lim, mu*G):.0f} in/s^2")
print()
for n,g,p,s in sorted(items, key=lambda r:-r[1]): print(f"  {g:7.0f} g  {n:45s} {s}")
