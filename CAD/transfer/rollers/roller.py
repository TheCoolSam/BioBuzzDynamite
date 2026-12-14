from pathlib import Path
import numpy as np, build123d as b, json, math
from cadbank import mesh
from pair_util57 import base,updated,scene,atlas,ob,gap,sep,fcl
D=Path(__file__).resolve().parent
C=Path('/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache')
half=(35.56,45.72,45.974)
def bz(o,w):return b.Pos(*o)*b.Box(*w)
def cy(o,a,r,w):return b.Plane(origin=tuple(o),z_dir=tuple(a)).location*b.Cylinder(r,w)
W=b.import_brep(str(C/'3632-4008-0048.brep'))
W=b.Pos(*(-W.bounding_box().center()))*W
assert W.bounding_box().size.Y<25
W=W.rotate(b.Axis.X,90)
def pair(z,yaw,hardware=True):
 p=[];an=np.radians(yaw);n=np.array([np.cos(an),np.sin(an),0]);a=np.cross([0,0,1],n)
 for sign in [-1,1]:
  ctr=np.array([0,0,z])+sign*57*n
  s=b.Plane(origin=tuple(ctr),z_dir=tuple(a)).location*W;s.color=b.Color('#ecb75c');s.label='goBILDA 3632-4008-0048 48 mm Gecko';p.append(s)
  if hardware:
   for d,r,w in [(0,4.66,48),(17,7.5,5),(-17,7.5,5)]:
    s=cy(ctr+a*d,a,r,w);s.color=b.Color('#6ec0c1');p.append(s)
 return p
def obj(s):
 v,t,_=mesh(s,.35,.45);h=fcl.BVHModel();h.beginModel(len(t),len(v));h.addSubModel(v.astype(float),t);h.endModel()
 return h,np.array([v.min(0),v.max(0)])
def invoke(o):return fcl.CollisionObject(o[0])
p1=pair(130,0);p2=pair(175,90)
for x in [35.56,45.974]:
 s=b.Pos(0,0,152.5)*b.Sphere(x);s.color=b.Color('#8a9bff',.37)
 M=b.Compound(children=p1+p2+[s]);nm=D/f'R-roller-{x:.3f}-HOLD.step';b.export_step(M,str(nm));assert len(b.import_step(str(nm)).solids())==len(M.solids())
b.export_brep(b.Compound(children=p1+p2),str(D/'R-roller-HOLD.brep'))
report={'gap_mm':66.0,'ball_radial_tire_intrusion':{str(r):r-33 for r in half},'pollen_support':{},'screen':{}}
for w in (16,24,36):
 d=w+33;r=half[0]
 # Optimistic centerline window; no wheel deformation, wear, or margin modeled.
 report['pollen_support'][str(w*2)]=dict(coplanar_pitch_min=2*w,tangent_pitch_max=2*math.sqrt((r+w)**2-d*d),nant_worst_radial_trial=half[-1]-33)
V=updated(base()); retained=lambda n:n.startswith(('Y/','H/','K/'))
for m in ('Pollen','Nectar'):
 for pitch in (-20,0,20):
  for yaw in (-145,-90,-45,0,45,90,145):
   U={n:g for n,g in scene(V,m,pitch=pitch,yaw=yaw).items()if retained(n)}
   fixtures=atlas(U,[-118,-118,68],[118,118,222]);out={};cnt=0
   for i,s in enumerate(p1+p2):
    s=s if i<len(p1) else s.rotate(b.Axis.Z,yaw-90)
    a,B=obj(s);a=invoke((a,B))
    for n,p,g in fixtures:
     if sep(B,p)>3:continue
     cnt+=1;d=gap(a,ob(n,g))
     if d<3:out[n]=min(out.get(n,100),d)
   report['screen'][f'{m}/{pitch}/{yaw}']=dict(fixture_count=len(fixtures),compared=cnt,clashes=[k for k,x in sorted(out.items()) if x<0],closest=sorted(out.items(),key=lambda z:z[1])[:8])
   (D/'roller.json').write_text(json.dumps(report,indent=2))
