from rig import *
from updateframe import updated
import json
from pathlib import Path
from pair_util57 import cyl as fcyl,box as fbox
D=Path(__file__).parent
A=211.;Z=136.;L=82.5
WHEELC=[('Pollen',35.56,89.12),('Nectar',45.974,109.948)]
v=updated(base())
def scan(xx,zz,xf):
 c=abs(xf-xx);beltLength=2*c+80
 g={'forward_shaft':fcyl((xf,0,zz),(0,1,0),4.66,110),'rear_shaft':fcyl((xx,0,zz),(0,1,0),4.66,110)}
 for i,y in enumerate((-15,15)):
  for j,xp in enumerate((xx,xf)):g[f'pulley{i}.{j}']=fcyl((xp,y,zz),(0,1,0),14.415,12)
  for j,zp in enumerate((zz+13.5,zz-13.5)):
   g[f'belt{i}.{j}']=fbox(((xx+xf)/2,y,zp),(c,9.,2.6))
 out={}
 for mode,r,h in WHEELC:
  s=scene(v,mode,pitch=-20)
  fs=[(n,bound(q),q)for n,q in s.items()if n.startswith(('K/','P/','Y/'))]
  near=[]
  for n,(a,B)in g.items():
   for name,F,q in fs:
    if sep(B,F)<15:near.append((gap(a,obj(q)),n,name))
  out[mode]={'comparisons':len(near),'nearest':min(near,default=None),'clashes':[n for n in near if n[0]<0],'ball_center_z':zz+14.415+r}
 return dict(front=xf,rear=xx,z=zz,belt_pitch_length=beltLength,scene=out)
checks=[]
for rear in (32.5,37.5,42.5):
 for CL in (455,465,475,485):
  for Zb in (24.,27.,30.):
   checks.append(scan(rear,Zb,rear+(CL-80)/2))
out=sorted(checks,key=lambda k:(sum(len(q['clashes'])for q in k['scene'].values()),abs(40.-(k['z']+14.415)),k['rear']))
(D/'candidate.json').write_text(json.dumps(out,indent=2))
print(out[:3],flush=True)
