"""D40 is a point-of-use search for hard-captured timing-bank guide rods. No frame anchor is modeled."""
from gear_flat34 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base())
def reg(m):
 return atlas({n:g for n,g in m.items() if n.startswith(('K/','Y/','P/'))},[29,-146,-5],[256,146,153])
S={tag:reg(scene(v,tag)) for tag in RADII}
out={}
for s in [-1,1]:
 r=RADII['Pollen'];n=RADII['Nectar']
 a=s*M;k=-s*N
 V=np.array([0.,0.,r+7])+s*(r+16-7.2)*N
 run=(n-r)*(np.array([0.,0.,1.])+s*N); L=np.linalg.norm(run); d=run/L
 rows={}
 for x0 in (60.,94.,128.,162.,196.,230.):
  good=[];rej=[0,0,0,0]
  for x,a0,offset in itertools.product(np.arange(x0-3,x0+5.1,2.),(15.,20.,48.,52.,56.,60.,64.),(-32.,-28.,-24.,-20.,17.,22.,27.)):
   p=V+[x,0,0]+a0*a+offset*k
   rod=cyl(p+run/2,d,3.,L+24.)
   car=[cyl(p+u*run,d,6.5,12.)for u in (0.,.5,1.)]
   clear=min((score(g,q)for q in S.values() for g in [rod]+car))
   if clear[0]<2:rej[0]+=1;continue
   min_ball=999.
   for i,t in enumerate((0.,.5,1.)):
    rt=r+t*(n-r);bb=(1-t)*r+t*n+7
    q=fcl.CollisionObject(fcl.Sphere(rt),fcl.Transform(np.array([x,0,bb])))
    min_ball=min(min_ball,gap(q,car[i][0]),gap(q,rod[0]))
   if min_ball<2.:rej[1]+=1;continue
   mm=999.
   for u in (0.,.5,1.):
    C=V+u*run
    rr=[(x,p)for x in SC]
    for xj in SC:
     if abs(xj-x)>31:continue
     W=C+[xj,0,0]
     bits=[cyl(W,a,16,16),cyl(W+20.5*a,a,4.66,47),cyl(W+32*a,a,10.4,14)]
     if xj<246:bits.append(cyl(W+[17,0,0]+32*a-OP*k,a,8.8,14))
     mm=min(mm,min(gap(c, g[0])for g in bits for c in (car[int(2*u)][0],rod[0])))
   if mm<2:rej[2]+=1;continue
   # Outward distance to side plate is relevant; this is not a closed load path.
   good.append(dict(x=x,axial=a0,normal=offset,fixture=clear,both_balls=min_ball,drive_gap=mm,pollen=p.tolist(),nectar=(p+run).tolist(),stroke=L,rod_length=L+24.))
  rows[str(x0)]=dict(rejections=rej,options=sorted(good,key=lambda g:-min(g['both_balls'],g['drive_gap'])))
  print(s,x0,len(good),rej,rows[str(x0)]['options'][:1],flush=True)
 out[s]=rows
(U/'d40_guide_mid.json').write_text(json.dumps(out,indent=2))
