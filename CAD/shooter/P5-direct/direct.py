"""P5 exact stock wheel A/B on P4 straight-return lift. Existing H12 surrounding fixtures at three pitch samples; HOLD."""
from pathlib import Path
import numpy as np, json, math
import build123d as b
from rig import *
from diagonal_feed import atlas,ob
from updateframe import updated
U=Path(__file__).parent
V=updated(base()); g={}
for mode in ('Pollen','Nectar'):
 for pitch in (-20.,0.,20.):
  S=scene(V,mode,pitch)
  g[mode,pitch]=atlas({n:h for n,h in S.items()if n.startswith(('H/','Y/')) and n not in ('H/Rhino_R','H/Rhino_L')},[-70,-110,141],[176,110,340])
def entity(g):
 v,f,_=mesh(g,.32,.50);m=fcl.BVHModel();m.beginModel(len(f),len(v));m.addSubModel(v.astype(float),f);m.endModel()
 return m,v
def vol(g):return sum(s.volume for s in g.solids())if g else 0.
P=Path('/opt/ragnar-workbench/staging/ragnar_gridlift/grid_paddle.py').read_text()
env={'b':b};exec(P[P.index('def bx('):P.index('parts=[solid]')],env)
BL=env['solid']
A=8/(2*math.tan(math.pi/10.))
B0=b.Pos(-39.5+A,0,176)*b.Rot(0,90,0)*BL
out=[];W={}
for diam in (96,120):
 s=b.import_brep(str(U/f'Rhino{diam}.brep')); W[diam]=(s,*entity(s))
for diam,x in ((96,90.),(96,78.),(96,74.),(96,72.),(120,90.),(120,87.)):
 s,M,m=W[diam]; specs=[]; parts=[]
 for k,d in [('L',-90.),('R',90.)]:
  frame=T(x,0.,248.)@X(d)
  o=fcl.CollisionObject(M,Ftr(frame)); B=bb(points(m,frame))
  specs.append((k,o,B));parts.append(mv(s,frame))
 runs=[]
 for (md,p),ff in g.items():
  hit=[];near=[];n=0
  for k,o,B in specs:
   for name,C,G in ff:
    if sep(B,C)>3.000001:continue
    d=gap(o,ob(name,G));n+=1;near.append((d,k,name))
    if d<0:hit.append(k+':'+name)
  runs.append(dict(mode=md,pitch=p,hits=hit,narrowphase=n,near=min(near,default=None)))
 rec={}
 for name,r in [('Pollen',35.56),('Nectar-nominal',45.72),('Nectar-field',45.974)]:
  z=182.5+r
  S=b.Pos(0,0,z)*b.Sphere(r)
  body=tuple(vol(p.intersect(S))for p in parts)
  rec[name]=dict(top_z=z,planar_radial_overlap=r+diam/2.-math.hypot(x,248.-z),exact_rigid_sphere_common_volume=body)
 rec['paddle_top_common_volume']=tuple(vol(p.intersect(B0))for p in parts)
 out.append(dict(diam=diam,axle_x=x,axis_z=248.,ball_contact=rec,fixtures=runs))
 print(diam,x,rec,[(c['mode'],c['pitch'],c['hits'])for c in runs],flush=True)
 if (diam,x) in ((96,74.),(120,90.)):
  CC=b.Compound(children=parts+[B0,b.Pos(0,0,218.06)*b.Sphere(35.56)])
  f=U/f'P5-{diam}-{int(x)}-HOLD.step';b.export_step(CC,str(f))
  read=b.import_step(str(f));assert len(read.solids())==4
(U/'direct.json').write_text(json.dumps(dict(candidates=out,scope='Actual OEM wheels, no moved axle bearing, sector, hub, or hood fixture. Legacy H surrounding geometry retained at three pitches. Intersections are body conflicts, not traction; only named wheel pair explicitly replaced.'),indent=2))
