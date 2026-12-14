from pathlib import Path
exec((Path(__file__).parent/'coax_sweep.py').read_text().split("print('coaxial drive')")[0])
for sign in (-1.,1.):
 for x in [231.,236.,240.,244.,247.,250.]:
  v=C['Motor'];z=136.+sqrt(82.5**2-(x-211.)**2)
  q=moved(v,[x,0.,z]) if sign<0 else shift(v,[x-231,0.,z-216.0390529679106])
  w=proxy(q);out=[]
  for n,u in F.items():
   if u['model']!='h09':continue
   B=u['B'];
   if B[0,2]>q['B'][1,2]+4. or B[1,2]<q['B'][0,2]-4. or np.linalg.norm(np.max(abs(B[:,:2]),axis=0))<x-23.:continue
   h=proxy(u);data=[]
   for ang in np.arange(-42.,43.,.5)*(-sign):
    theta=radians(ang);h.setTransform(fcl.Transform(np.array([[cos(theta),-sin(theta),0.],[sin(theta),cos(theta),0.],[0.,0.,1.]]),np.zeros(3)))
    if fcl.collide(w,h,fcl.CollisionRequest(),fcl.CollisionResult()):data.append((-1.,ang))
    else:data.append((fcl.distance(w,h,fcl.DistanceRequest(),fcl.DistanceResult()),ang))
   if min(data)[0]<6.:out.append((n,round(float(min(data)[0]),3),float(min(data)[1]),sum(g<0 for g,a in data)))
  print(sign,x,round(z,3),out,flush=True)
