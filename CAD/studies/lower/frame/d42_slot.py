"""Try flat positively captured slots instead of unsupported axial-guide endcaps at the left rear."""
from support41 import *
import build123d as b
from cadbank import mesh
v=updated(base())
r=RADII['Pollen'];R2=RADII['Nectar'];s=1
run=(R2-r)*(np.array([0.,0.,1.])+N);L=np.linalg.norm(run);d=run/L
f=np.cross(d,[1.,0,0]);Xd=np.array([1.,0.,0.])
out={}
def gap_all(group,fixtures):
 return min(score(a,f)for a in group for f in fixtures.values())
ss={n:atlas({k:g for k,g in scene(v,n).items() if k.startswith(('K/','Y/','P/'))},[30,40,0],[84,135,120])for n in RADII}
for x,h,o in itertools.product(np.arange(52.,66.01,1.),(49.,52.,54.,56.,58.),(-18.,-20.,-22.,-25.)):
 p=shaft_dim(r,s,x,h,o);q=p+run
 for cap in (4.25,4.75,5.25):
  K=[]
  K.append((fcl.CollisionObject(fcl.Box(3.43,2*cap,L),fcl.Transform(np.column_stack((Xd,f,d)),(p+q)/2)),np.array([(p+q)/2-(abs(np.column_stack((Xd,f,d)))@np.array([3.43,2*cap,L]))/2,(p+q)/2+(abs(np.column_stack((Xd,f,d)))@np.array([3.43,2*cap,L]))/2])))
  K.extend(cyl(e,Xd,cap,3.43)for e in (p,q))
  cg=gap_all(K,ss)
  if cg[0]<2.0:continue
  slide=[]
  for u in (0.,.25,.5,.75,1.):
   q0=p+u*run
   # A removable 8mm head or washer and two side spacers need 11mm axially.
   hd=cyl(q0,Xd,4.0,11)
   g=gap_all([hd],ss)
   ball=fcl.CollisionObject(fcl.Sphere(r+(R2-r)*u),fcl.Transform(np.array([x,0,r+(R2-r)*u+7])))
   bdt=min(gap(ball,k[0])for k in K+[hd])
   wt=min([g[0],bdt])
   slide.append([wt,u,g[1]])
  zz=min(slide)
  if zz[0]>=2:out[f'{x}/{h}/{o}/{cap}']=dict(gap=cg,slider=zz,p=p.tolist(),q=q.tolist(),capsule=cap,nominal_end_ligament=cap-2.2)
print('passed',len(out),'top',sorted(out.items(),key=lambda i:-min(i[1]['gap'][0],i[1]['slider'][0]))[:10],flush=True)
(U/'d42_slot.json').write_text(json.dumps(out,indent=2))
