"""Local OEM package check, not a mount, release, or run-speed test."""
from rig import *
from updateframe import updated
from diagonal_feed import atlas,ob
import build123d as b
import json
from pathlib import Path
U=Path(__file__).parent; C=CACHE
a=json.loads((U/'fullbody.json').read_text())['all']
keep=[q for q in a if q['inboard'] and q['nearest'][0]>=2 and q['plane']==39 and q['side']==-1 and q['nominal_belt_mm'] in (180,200,225)]
keep=sorted(keep,key=lambda x:(x['nominal_belt_mm']!=225,-x['nearest'][0],abs(x['angle']-50)))[:9]
master={'motor body':restore('K_000'),'motor output':restore('K_001'),'motor block':restore('K_002')}
pulley=b.import_brep(str(C/'3417-4008-0016.brep'))
for i,k in enumerate(master): pass
shape={}
def meshobj(g):
 v,f,_=mesh(g,.18,.4);h=fcl.BVHModel();h.beginModel(len(f),len(v));h.addSubModel(v.astype(float),f);h.endModel()
 return h,bb(v)
for n,g in master.items():shape[n]=meshobj(g)
v=updated(base()); audit={}; fixtures={}
for m in ('Pollen','Nectar'):
 d=scene(v,m,pitch=-20.)
 fixtures[m]=atlas(d,[-52.,-125.,22.],[66.,118.,118.])
def cassette_objects():
 import os
 os.environ['PADDLE_FORWARD']='1'
 f=Path('/opt/ragnar-workbench/staging/ragnar_opt_paddle/paddle.py')
 scope={'__file__':str(f)}
 exec(f.read_text().split('comp=b.Compound')[0],scope)
 retained=scope['m']
 assert len(retained)>=20 and 'low_motor_reserve' in retained
 return [(name,*meshobj(body)) for name,body in retained.items() if name!='low_motor_reserve']
cam=cassette_objects()
result=[]
for row in keep:
 x,z=row['center']; y=-row['plane']; face=y+14.
 t=T(x,face,z)@X(180.)
 hits=[]; near=(30.,'none','none');count=0
 for n,(o,B) in shape.items():
  O=fcl.CollisionObject(o,Ftr(t));lo,hi=B
  A=bb(points(np.array(list(__import__('itertools').product(*B.T))),t))
  for m,D in fixtures.items():
   for name,C_,g in D:
    if sep(A,C_)>=near[0]:continue
    d=gap(O,ob(name,g));count+=1;near=min(near,(float(d),n,f'{m}:{name}'))
    if d<0:hits.append((n,m,name))
  for name,P,C_ in cam:
   if sep(A,C_)>=max(near[0],0.01):continue
   d=gap(O,fcl.CollisionObject(P));count+=1;near=min(near,(float(d),n,'cassette:'+name))
   if d<0:hits.append((n,'cassette',name))
 result.append(dict(candidate=row,comparison_count=count,nearest=near,clashes=sorted(set(hits))))
 print(row['nominal_belt_mm'],row['angle'],near,hits[:6],flush=True)
(U/'native.json').write_text(json.dumps(dict(cases=result,legacy_cam_components=[k for k,*_ in cam],scope='OEM donor bodies and block only. No landed mount or structural/traction claim.'),indent=2))
