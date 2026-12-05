import math, json, numpy as np, pathopt as po
po.A_MAX = po.D_MAX = 60.0; po.A_LAT = 70.0
po.shot_pose = lambda cell, rng, outward, phi: (56.8498, 28.9887, math.radians(90)) if outward > math.pi else (57.2592, 112.4669, math.radians(270))
T,s1,s2,L = po.plan(0.0, 0.0, starts=8)
print('total', round(T,2))
for i,l in enumerate(L):
    P=np.array(l['P']); print(i, l['kind'], 't=%.2f'%l['t'], 'coll=%.2f'%l['coll'], 'C1', np.round(P[1],2).tolist(), 'C2', np.round(P[2],2).tolist(), 'end', np.round(P[3],2).tolist())
json.dump(dict(legs=L), open('final_plan_teamspots.json','w'))
