"""Mode-indexed diagonal-size nips and intake/annulus witness. Keep all source outside the frozen baseline."""
import itertools, json,time
from pathlib import Path
from rig import *
D=Path(__file__).resolve().parent
R=16.
def cyl(center,axis,r,w):
 axis=np.asarray(axis);u=np.cross([1.,0,0],axis)
 if np.linalg.norm(u)<1e-9:u=np.cross([0.,1.,0.],axis)
 u/=np.linalg.norm(u)
 V=np.column_stack((u,np.cross(axis,u),axis))
 o=fcl.CollisionObject(fcl.Cylinder(r,w),fcl.Transform(V,np.array(center,dtype=float)))
 half=r*np.sqrt(np.maximum(0,1-axis*axis))+.5*w*abs(axis)
 return o,np.array(center)+np.array([-1,1])[:,None]*half
def box(center,sz):
 center=np.array(center,dtype=float);sz=np.array(sz,dtype=float)
 return fcl.CollisionObject(fcl.Box(*sz),fcl.Transform(center)),center+np.array([-1,1])[:,None]*sz/2
def score(g,row,minreq=2.):
 F,B=g
 if B[0,2]<minreq:return (B[0,2],'floor')
 best=min((B[0,2],'floor'),(3.0,'>=3'))
 for n,p,o in row:
  d=sep(B,p)
  if d>max(best[0],minreq):continue
  w=gap(F,ob(n,o))
  if w<best[0]:best=(w,n)
 return best
@functools.lru_cache(maxsize=15)
def obj_small(key):
 v,f=verts(key)
 # True OEM face mesh; no decimation. FCL is built only where narrower box screen overlaps.
 m=fcl.BVHModel();m.beginModel(len(f),len(v));m.addSubModel(v.astype(np.float64),f);m.endModel()
 return m
def ob(n,q):
 return fcl.CollisionObject(obj_small(q['key']),Ftr(q['T']))
def ring_clear(thing,safeZ=151.):
 p,B=thing
 return B[1,2]<=safeZ+1e-9
def atlas(d,lo,hi):
 out=[]
 local={key:t["bounds"] for tag in set(g['key'].rsplit('_',1)[0] for g in d.values()) for key,t in loadjson(BANK/(tag+"_components.json")).items()}
 for n,g in d.items():
  B=np.array(local[g["key"]]);b=bb(points(np.array(list(itertools.product(*B.T))),g["T"]))
  if ((b[1]<lo)|(b[0]>hi)).any():continue
  out.append((n,b,g))
 return out
def spatial(X,Z,y,theta,slant,r,squeeze=6.0,armspan=21.):
 # Local frame: t follows ball; W lies in XZ away from center of curvature.
 ca,sa=np.cos(np.radians(theta)),np.sin(np.radians(theta))
 t=np.array([-ca,0.,sa]);w=np.array([sa,0.,ca]);vy=np.array([0.,1.,0.])
 c=np.array([X,y,Z])
 a=np.radians(slant)
 n=np.cos(a)*w+np.sin(a)*vy
 m=np.cos(a)*vy-np.sin(a)*w
 assert abs(np.dot(m,n))<1e-10 and abs(np.dot(n,t))<1e-10
 positions={}
 for s in [-1,1]:
  wc=c+s*(r+R-squeeze)*n
  axis=m*s
  positions[s]={'at':wc,'axis':axis,'wheel':cyl(wc,axis,R,16.),
    # A single rigid driven stub continues on the OUTWARD end of its slanted axis.
    'axle':cyl(wc+(armspan/2+4.)*axis,axis,4.66,armspan+8.),
    'outer_brg':cyl(wc+armspan*axis,axis,7.5,5.)}
 return positions
def planar(v):
 out={}
 for tag,r in RADII.items():
  d=scene(v,tag,pitch=-20)
  d={n:q for n,q in d.items()if n.startswith(('K/','Y/','P/'))}
  q=atlas(d,[-48.,-97.,-3.],[246.,97.,198.])
  print('fixture count',tag,len(q),flush=True)
  o={}
  for xp in (194.,165.,136.,107.,79.,51.,32.,17.,4.,0.):
   mode=[]
   # Keep opt centered, permit the later planner to choose P/N heights independently.
   zr=np.r_[r+np.arange(2.,14,1.),np.arange(60.,150.001,4.)] if xp<=51 else r+np.arange(2.,13.,1.)
   angle=(0,8,18,30,45,60,75,90)if xp<=51 else (0,)
   for z,phi,theta in itertools.product(sorted(set(zr)),(53.,55.,57.,60.,65.,70.,78.,85.,90.),angle):
    s=spatial(xp,z,0.,theta,phi,r)
    # Rotation at this throat: keep new stationary feed hardware below Z151.
    mm=[]
    for si,g in s.items():
     for k in ['wheel','axle','outer_brg']:
      n=g[k]
      di,part=score(n,q)
      if not ring_clear(n) and xp<=79:
       di,part=-1.,'stator top'
      mm.append((di,part,si,k))
    m=min(mm)
    if m[0]>=2.:
     mode.append([round(float(z),3),phi,theta,m,[g['at'].round(3).tolist()for g in s.values()]])
   print(tag,'x',xp,'stations',len(mode), 'theta',sorted(set(c[2]for c in mode)), 'first',mode[:2],flush=True)
   o[str(xp)]=mode
  out[tag]=o
 (D/'diagonal_stations.json').write_text(json.dumps(out,indent=1))
if __name__=='__main__':planar(base())
