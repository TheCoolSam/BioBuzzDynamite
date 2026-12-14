import math,json,numpy as np
from pathlib import Path
from pair_util57 import base,updated,scene,atlas,ob,gap,sep,cyl
D=Path(__file__).resolve().parent
V=updated(base())
out={}
for m in ('Pollen','Nectar'):
 for p in (-20,0,20):
  for yaw in (-145,-90,-45,0,45,90,145):
   shapes=[]
   for z,angle in ((130,0),(175,90+yaw)):
    t=math.radians(angle);n=np.array([math.cos(t),math.sin(t),0]);a=np.cross([0,0,1],n)
    for sign in (-1,1):
     c=sign*57*n+np.array([0,0,z])
     for dx,r,w,nm in [(0,24,16,'wheel'),(0,4.66,48,'shaft'),(-17,7.5,5,'bearing A'),(17,7.5,5,'bearing B')]:
      shapes.append((str(z)+'/'+str(sign)+'/'+nm,cyl(c+a*dx,a,r,w)))
   U={n:g for n,g in scene(V,m,pitch=p,yaw=yaw).items()if n.startswith(('Y/','H/','K/'))}
   fs=atlas(U,[-118,-118,68],[118,118,222]);near=[]
   for nn,(A,B) in shapes:
    for fn,F,g in fs:
     if sep(B,F)<=3:near.append((gap(A,ob(fn,g)),nn,fn))
   out[f'{m}/{p}/{yaw}']=dict(broad_fixture_count=len(fs),distance_pair_count=len(near),minimum=min(near,default=None),clashes=[n for n in sorted(near)if n[0]<0])
   (D/'audit_envelope.json').write_text(json.dumps(out,indent=2))
print(len(out),sum(bool(x['clashes'])for x in out.values()),flush=True)
