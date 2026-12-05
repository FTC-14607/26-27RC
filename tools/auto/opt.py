import math, itertools
# Field (Pedro coords, inches). Red side x<72. Hive frame obstacle ~x[52.5,91.5] y[47.3,96.7].
START=(56,9.06,90)
S1=(56.85,28.99,90)     # shoot spot for BOTTOM cell (team's own spot, RedUpAuto)
S2=(57.26,112.47,270)   # shoot spot for TOP cell
SRC={'G':(11.28,11.01,270),   # red GARDEN, bottom-left corner
     'FL':(12.23,48.34,180),  # left-wall FLOWER
     'FT':(45.67,129.88,90)}  # top-wall FLOWER
PARK=(10.57,115.98,180)       # red LOADING ZONE
W=(26,72)                      # corridor waypoint left of the hive frame
def region(p): return 'lo' if p[1]<60 else 'hi'
def dist(a,b):
    if region(a)!=region(b) and min(a[0],b[0])>20:  # crossing past the frame
        return math.dist(a[:2],W)+math.dist(W,b[:2])
    if region(a)!=region(b): return math.dist(a[:2],W)+math.dist(W,b[:2])
    return math.dist(a[:2],b[:2])
def drive_t(a,b,V,A,settle):
    d=dist(a,b); dturn=abs(((b[2]-a[2]+180)%360)-180)
    t = 2*math.sqrt(d/A) if d < V*V/A else d/V + V/A
    t=max(t, math.radians(dturn)/4.0)
    return t+settle
def run(order, cfg, park=True, verbose=False):
    V,A,settle,shot_t,dwell,p = cfg['V'],cfg['A'],cfg['settle'],cfg['shot'],cfg['dwell'],cfg['p']
    t=0; pos=START; log=[]
    up='B'; need=3.0; inup=0.0; tips=0
    def shoot(n):
        nonlocal t,pos,up,need,inup,tips
        spot = S1 if up=='B' else S2
        t += drive_t(pos,spot,V,A,settle); pos=spot
        t += shot_t
        inup += n*p
        if inup >= need-1e-9:
            tips+=1; up = 'T' if up=='B' else 'B'; inup=0; need=8.0   # extra balls spill
        log.append((round(t,2),'shoot@'+('S1' if spot==S1 else 'S2'),tips))
    shoot(4)
    for s in order:
        src=SRC[s]
        t+=drive_t(pos,src,V,A,settle)+dwell; pos=src
        log.append((round(t,2),'pick '+s,tips))
        # would we still have time to shoot and park?
        spot = S1 if up=='B' else S2
        tt = t+drive_t(pos,spot,V,A,settle)+shot_t+(drive_t(spot,PARK,V,A,settle) if park else 0)
        if tt>cfg['deadline']: log.append((round(t,2),'NO TIME to shoot '+s,tips)); break
        shoot(4)
    if park:
        t+=drive_t(pos,PARK,V,A,settle); log.append((round(t,2),'park',tips))
    pts = 20*tips + 3 + (5 if park and t<=30 else 0)
    if verbose:
        for l in log: print('   ',l)
    return pts,tips,t,log
CUR =dict(V=45,A=45,settle=0.30,shot=0.50,dwell=1.50,p=0.70,deadline=29.5)  # today: 0.25s fire + 0.25s pull-down, 1.5s intake wait
NEW =dict(V=45,A=45,settle=0.20,shot=0.20,dwell=0.50,p=0.90,deadline=29.5)  # angle-release catapult, intake while driving
for name,cfg in [('CURRENT',CUR),('NEW',NEW)]:
    print('=====',name,cfg)
    res=[]
    for k in range(0,4):
        for order in itertools.permutations(SRC,k):
            pts,tips,t,log=run(order,cfg)
            res.append((pts,-t,order,tips,t))
    res.sort(reverse=True)
    for r in res[:6]: print(r[0],'pts',r[3],'tips',round(r[4],1),'s',r[2])
    print(' best plan:'); run(res[0][2],cfg,verbose=True)
# team's current RedUpAuto order: preload S1, G, S2, FL, S2, FT, S2, park  (always S2 after first)
print('===== RedUpAuto route timing (current settings, ignoring tip flip)')
seq=[START,S1,SRC['G'],S2,SRC['FL'],S2,SRC['FT'],S2,PARK]
t=0
for a,b in zip(seq,seq[1:]): t+=drive_t(a,b,CUR['V'],CUR['A'],CUR['settle'])
t+=4*CUR['shot']+3*CUR['dwell']; print(' total',round(t,1),'s')

# ---------- Monte Carlo: each ball scores with prob p; tip when the up cell reaches its threshold
import random
def mc(order, cfg, partner_balls=0, n=4000, park=True):
    tot=0; tipsum=0; parkok=0
    for _ in range(n):
        V,A,settle,shot_t,dwell,p=cfg['V'],cfg['A'],cfg['settle'],cfg['shot'],cfg['dwell'],cfg['p']
        t=0; pos=START; up='B'; need=3; inup=0; tips=0; first=True
        def shoot():
            nonlocal t,pos,up,need,inup,tips,first
            spot=S1 if up=='B' else S2
            t+=drive_t(pos,spot,V,A,settle); pos=spot; t+=shot_t
            made=sum(random.random()<p for _ in range(4))
            inup+=made
            if inup>=need:
                tips+=1; up='T' if up=='B' else 'B'; need=8; inup=0
                if first and partner_balls:   # partner fires its preload into the new up cell after our tip
                    inup+=sum(random.random()<p for _ in range(partner_balls))
            first=False
        shoot()
        for s in order:
            src=SRC[s]; t+=drive_t(pos,src,V,A,settle)+dwell; pos=src
            spot=S1 if up=='B' else S2
            if t+drive_t(pos,spot,V,A,settle)+shot_t+drive_t(spot,PARK,V,A,settle)>cfg['deadline']: break
            shoot()
        t+=drive_t(pos,PARK,V,A,settle)
        pk = t<=30
        tot+=20*tips+3+(5 if pk else 0); tipsum+=tips; parkok+=pk
    return tot/n, tipsum/n, parkok/n
print()
for name,cfg in [('CURRENT p=.7',CUR),('NEW p=.9',NEW),('NEW p=.8',dict(NEW,p=0.8))]:
    for partner in (0,4):
        best=max(((mc(o,cfg,partner,1500),o) for k in range(4) for o in itertools.permutations(SRC,k)), key=lambda r:r[0][0])
        print(f'{name:14s} partner={partner}: best order {best[1]} -> exp pts {best[0][0]:.1f}, exp tips {best[0][1]:.2f}, park {best[0][2]:.0%}')
print('\nTeam RedUpAuto order (G,FL,FT) with CURRENT catapult:', [round(x,2) for x in mc(('G','FL','FT'),CUR,0)])
print('Same order with NEW catapult:', [round(x,2) for x in mc(('G','FL','FT'),NEW,0)])
