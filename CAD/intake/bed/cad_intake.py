import build123d as b, numpy as np, math,json
from pathlib import Path
from rig import base as baseline,scene,obj,gap,sep,bound
from updateframe import updated
from pair_util57 import box as fbox, cyl as fcyl
from cadbank import mesh
import fcl
D=Path(__file__).parent
R=32.5; F=R+math.sqrt(202.5**2-5**2); Z=27.; ZF=22.; yL=15.; yDrive=58.
A=(-39.5,37.)
catalog={'drive':[],'custom':[],'mounted':[]}
def box(c,d):
 return b.Pos(*c)*b.Box(*d)
def cy(x,y,z,r,w):
 return b.Pos(x,y,z)*b.Rot(90,0,0)*b.Cylinder(r,w)
def add(group,n,o):
 o.label=n; catalog[group].append((n,o));return o
def loop(pair,y,w=9.,r=14.415,h=2.95):
 a,c=np.asarray(pair); d=c-a;L=np.linalg.norm(d)
 cx,cz=(a+c)/2
 theta=math.degrees(math.atan2(d[1],d[0]))
 def pill(r,w):return box((cx,y,cz),(1.,1.,1.)) if False else (b.Pos(cx,y,cz)*b.Rot(0,-theta,0)*b.Box(L,w,2*r)).fuse(cy(*[a[0],y,a[1]],r,w),cy(*[c[0],y,c[1]],r,w))
 return pill(r,w)-pill(r-h,w+2)
def place_hub(x,y,z):
 return cy(x,y,z,7.,4.5)-cy(x,y,z,4.7,6)
for end,x,z in [('rear',R,Z),('front',F,ZF)]:
 add('drive',f'8 mm REX {end} shaft envelope',cy(x,(yDrive-45.)/2,z,4.66,yDrive+45.+12.))
 for y in (-yL,yL):add('drive',f'{end} 16T installed spinning envelope',cy(x,y,z,13.9,12)-cy(x,y,z,4.65,14))
 for y in (-40,40):add('drive',f'{end} {y:g} 1611 bearing envelope',place_hub(x,y,z))
for yc in (-yL,yL):
 add('drive',f'485 mm 5M loop at Y{yc:g}',loop(((R,Z),(F,ZF)),yc))
for x,z in [A,(R,Z)]:
 add('drive','225 drive 16T pulley envelope',cy(x,yDrive,z,13.9,12)-cy(x,yDrive,z,4.65,14))
add('drive','225 mm 5M shared-drive loop envelope',loop((A,(R,Z)),yDrive))
for yc in (-40,40):
 base=box(((F+R)/2,yc,25.5),(F-R+25.,3.43,29.))
 for x,z in ((R,Z),(F,ZF)):
  base-=cy(x,yc,z,7.05,8)
 # One aperture extends toward rear (retraction) for bearing carrier. It is not the bearing seat.
 base-=box((F-1.75,yc,ZF),(3.5,8,14.1))
 for x in (R+14,F-14):
  for zz in (19.,35.):base-=cy(x,yc,zz,2.2,8.)
 add('custom',f'Side cheek {yc:g}; flat 3.43 plate with 4.4 mm holes, front seat needs keeper',base)
 for x in (R-8,F+8):
  # Unattached simple landing tab options, kept separate from validated drivetrain envelopes.
  tab=box((x,yc,18.),(12.,14.,4.))
  tab-=b.Pos(x,yc,18)*b.Cylinder(2.2,8)
  add('custom',f'Provisional shelf {x:g}/{yc:g}',tab)
for y in (-48,48):
 add('custom',f'Lift-off side fence {y:g}',box((132,y,57),(195,3,20)))
# Lead-in forks on the outside of the two belt surfaces (each inner face |Y|=22).
import importlib.util
toe_file=Path('/opt/ragnar-workbench/staging/ragnar_9225_dec13/pfiles/P17/toe.py')
spec=importlib.util.spec_from_file_location('previous_toe',toe_file)
toe_mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(toe_mod)
g=toe_mod.toe(xt=F,z=ZF,alpha=57,beta=28,r=14.415,gap=1.5,lane=22.)
def toe_fork(y):
 th=np.linspace(g['b'],g['a'],57)
 c=np.array([g['f'],g['u']]);v=-np.column_stack((np.sin(th),np.cos(th)))
 points=np.vstack((c+g['g']*v,c+(g['g']+2.5)*v[::-1]))
 wire=b.Wire.make_polygon([(x,y,z) for x,z in points],close=True)
 return b.Solid.extrude(b.Face(wire),(0,12,0))
for y in (-34.,22.):add('custom',f'Lead-in fork Y={y:g}',toe_fork(y))
def oc(c):
 vs,fs,_=mesh(c,.25,.45)
 bb=np.array([vs.min(0),vs.max(0)]);o=fcl.BVHModel();o.beginModel(len(fs),len(vs));o.addSubModel(vs.astype(float),fs);o.endModel()
 return fcl.CollisionObject(o),bb
gs={n:oc(s)for ls in catalog.values()for n,s in ls}
v=updated(baseline());audit={}
for mode,r in [('Pollen',35.56),('Nectar',45.974)]:
 d=scene(v,mode,pitch=-20.)
 fs=[(n,bound(q),q)for n,q in d.items()if n.startswith(('K/','P/','Y/'))]
 res=[]
 for n,(a,B)in gs.items():
  for k,Fb,q in fs:
   if sep(B,Fb)<=7:res.append((gap(a,obj(q)),n,k))
 audit[mode]={'total_objects':len(fs),'tested_pairs':len(res),'clashes':[q for q in res if q[0]<0],'min':min(res,default=None)}
 # Ball uses nearest belt edge (10.5 mm off center). Positive transfer needs drive and physical tests.
 s=b.Pos(24,0,Z+14.415+math.sqrt(r*r-10.5**2))*b.Sphere(r);s.label=mode+' approach centre witness'
 Cp=b.Compound(children=[o for xs in catalog.values() for _,o in xs]+[s])
 fn=D/f'Intake-Bed-{mode}-HOLD.step'; b.export_step(Cp,str(fn));assert len(b.import_step(str(fn)).solids())==len(Cp.solids())
b.export_brep(b.Compound(children=[o for xs in catalog.values() for _,o in xs]),str(D/'Intake-Bed-HOLD.brep'))
(D/'cad_audit.json').write_text(json.dumps(audit,indent=2))
print(audit,flush=True)
