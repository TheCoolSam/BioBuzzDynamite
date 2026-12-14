"""D39 dependency on intake height versus first transfer wheel setting, frozen stock triangles."""
from gear_flat34 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base())
x=246.
data={}
for ar in np.linspace(0,1,23):
 d=scene(v,'Pollen',arm=INTAKE0+ar*(INTAKEN-INTAKE0))
 data[ar]=atlas({n:g for n,g in d.items() if n.startswith(('P/','K/','Y/'))},[215,-116,0],[271,116,136])
out={}
for case,sg in (('straight',-1),('eccentric',-1),('eccentric',1)):
 for shift in (-.18,-.12,-.08,0,.08,.12,.18):
  bb=[]
  for u in np.linspace(0,1,23):
   phase=min(data,key=lambda a:abs(a-np.clip(u+shift,0.,1.)))
   r=RADII['Pollen'];qn=data[phase]
   for s in (-1,1):
    dd=(RADII['Nectar']-r)*(np.array([0.,0.,1.])+s*N)
    off=u*dd
    if case=='eccentric':
     d=np.linalg.norm(dd);a=dd/d;perp=np.array([0.,a[2],-a[1]])*sg;t=np.pi*(u-.5)/2
     off=dd/2+(d/math.sqrt(2))*math.sin(t)*a+((d/math.sqrt(2))*math.cos(t)-d/2)*perp
    c=np.array([x,0,r+7])+s*(r+16-7.2)*N+off
    q=score(cyl(c,s*M,16,16),qn)
    bb.append((q[0],u,phase,s,q[1]))
  out[f'{case}/{sg}/{shift}']=min(bb)
  print(case,sg,shift,min(bb),flush=True)
(U/'d39_phase.json').write_text(json.dumps(out,indent=2))
