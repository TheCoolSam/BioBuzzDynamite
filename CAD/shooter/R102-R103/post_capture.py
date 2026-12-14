from assembly98 import Joined
from rig import *
from pathlib import Path
D=Path(__file__).parent;A=Joined()
out={}
for mode,r,theta0 in [('Pollen',35.56,-16.),('Nectar',45.974,-15.)]:
 rows=[]
 for pitch in (-20.,0.,20.):
  G=A.group(mode,pitch)['hood']
  fittings={n:g for n,g in G.items()if any(k in n for k in ('Sleeve','Outlet_','Post_'))}
  pts=[]
  for u in np.arange(theta0,48.01,1.):
   w=np.deg2rad(u);rho=48+r-2
   p=np.array([90-rho*np.cos(w),0.,248+rho*np.sin(w)])
   objb=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(p))
   vals=[]
   for n,g in fittings.items():
    if sep(bound(g),(p-r,p+r))<12.:
     vals.append((gap(objb,obj(g)),n))
   pts.append((float(u),*min(vals,default=(None,None))))
  rows.append((pitch,pts))
  print(mode,pitch,'first support contact',next((u for u,d,n in pts if d is not None and d<=0),None),flush=True)
 out[mode]=rows
(D/'post_capture.json').write_text(json.dumps(out,indent=2))
