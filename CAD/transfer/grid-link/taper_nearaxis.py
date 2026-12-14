"""Narrow paddle wings to avoid sweeping receiver tires; leave Grid-Link mount width unchanged."""
from pathlib import Path
import json,numpy as np,build123d as b
from rig import *
D=Path(__file__).parent
def bx(c,s):return b.Pos(*c)*b.Box(*s)
def model(w,m):
 g=bx((0,0,7.2),(13,58,4.4))
 # full-width throat at mounting flange only, taper to a centered fork.
 p=np.array([[-29.,8.],[-w/2,19.],[-w/2,m],[w/2,m],[w/2,19.],[29.,8.]])
 face=b.Face(b.Wire.make_polygon([(-6.5,y,z)for y,z in p],close=True))
 t=b.Solid.extrude(face,(5.,0.,0.))
 g+=t
 for y in (-26.,-10.,10.,26.):g-=b.Pos(0,y,7.2)*b.Cylinder(2.2,8.)
 assert len(g.solids())==1 and g.is_valid
 return g
def meshobj(g):
 vv,ff,_=mesh(g,.30,.47);M=fcl.BVHModel();M.beginModel(len(ff),len(vv));M.addSubModel(vv.astype(float),ff);M.endModel()
 return M,vv
axis=(-np.sin(np.radians(55)),0.,np.cos(np.radians(55)))
groups={}
for mode in ('Pollen','Nectar'):
 rows=[]
 for s in (-1,1):
  C=np.array([10.,s*(47.5 if mode=='Pollen'else 55.),217.])
  for name,c,r,w in [('wheel',C,16.,16.),('shaft',C+14*np.array(axis),4.65,18.),('bearing',C+23*np.array(axis),7.5,5.)]:
   p=b.Plane(origin=tuple(c),z_dir=axis).location*b.Cylinder(r,w);M,v=meshobj(p);rows.append((f'{s}/{name}',M,v))
 ys={}
 for y in np.arange(-145,146,5):
  t=Z(y);ys[float(y)]=[(n,fcl.CollisionObject(m,Ftr(t)),bb(points(v,t)))for n,m,v in rows]
 groups[mode]=ys
all=[]
for X0,w,m in [(-27.,24.,24.),(-25.,24.,23.),(-23.,24.,22.),(-22.,28.,22.),(-21.,24.,21.)]:
 S=model(w,m);M,v=meshobj(S)
 for ZU in (173.,181.,189.):
  res={}; A=8/(2*np.tan(np.pi/10.))
  for mode,G in groups.items():
   tested=0; nearest=(7.,None,None,None);cnt=0
   scan=[(0.,X0+A,z)for z in np.linspace(ZU-16,ZU,9)]
   for a in np.arange(0,181,5):
    t=np.radians(a);scan.append((a,X0+A*np.cos(t),ZU+A*np.sin(t)))
   for a,x,z in scan:
    u=T(x,0,z)@Yrot(90-a);b0=bb(points(v,u));o=fcl.CollisionObject(M,Ftr(u))
    for y,Q in G.items():
     for n,p,B in Q:
      if sep(b0,B)>7.:continue
      d=gap(o,p);tested+=1
      cnt+=int(d<0)
      if d<nearest[0]:nearest=(float(d),float(a),y,n)
   res[mode]=dict(minimum=nearest,pairs=tested,intersections=cnt)
  row=dict(shaft_X=X0,width=w,max_reach=m,upper_Z=ZU,checks=res)
  all.append(row);print(row,flush=True)
good=[a for a in all if min(q['minimum'][0]for q in a['checks'].values())>1.]
for j,o in enumerate(good):
 f=D/f"Taper-{int(o['width'])}-{int(o['max_reach'])}-Z{int(o['upper_Z'])}-HOLD.step"
 S=model(o['width'],o['max_reach']);b.export_step(S,str(f));assert len(b.import_step(str(f)).solids())==1
(D/'taper_nearaxis.json').write_text(json.dumps(dict(screen=all,nominal_candidates=good,scope='Paddle mesh against nominal wheel/bearing/shaft envelopes at sampled yaw and phases. No integrated hood, load or screw check.'),indent=1))
