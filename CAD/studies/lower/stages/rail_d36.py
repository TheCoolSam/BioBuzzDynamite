from gear_flat34 import *
from pathlib import Path
from scipy.spatial.transform import Rotation
U=Path(__file__).parent
v=updated(base())
o={}
for mode,r in RADII.items():
 d=scene(v,mode);fixtures=atlas({n:g for n,g in d.items() if n.startswith(('K/','Y/','P/'))},[18,-115,0],[270,115,144])
 for span,x0,length in [('coupon',144,86),('full',144,222)]:
  for s in (-1,1):
   a=s*M;k=-s*N
   v0=np.array([x0,0,r+7])+s*(r+16-7.2)*N
   R=np.column_stack(([1.,0.,0.],k,a))
   for h in (23.5,45.0,46.0):
    c=v0-2.75*k+h*a
    sz=np.array([length,26,3.43]);dd=np.abs(R)@sz/2
    E=fcl.CollisionObject(fcl.Box(*sz),fcl.Transform(R,c)),np.array([c-dd,c+dd])
    # Track sphere against the *closed* rail blank; drilled apertures can only increase clearance.
    bpoint=np.array([x0,0,r+7])
    aabb_local=R.T@(bpoint-c);bs=np.linalg.norm(np.maximum(0,np.abs(aabb_local)-sz/2))-r
    joint='entry K/Y/P fixture; this is exact frame triangle and a closed rail envelope'
    o[f'{mode}/{span}/{s}/{h}']=dict(closest_fixture=score(E,fixtures),minimum_ball_mm=bs,comment=joint)
print(json.dumps(o,indent=1))
(U/'rail_d36.json').write_text(json.dumps(o,indent=2))
