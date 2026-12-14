"""After mode witness first-roller shape hit: sweep local rear shift, preserving other six nips."""
from gear_flat34 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base())
def f(g):return atlas({n:o for n,o in g.items() if n.startswith(('K/','Y/','P/'))},[205,-119,-9],[273,119,140])
fixed={tag:f(scene(v,tag))for tag in RADII};r=RADII['Pollen']
fn={}
for u in np.linspace(0.,1.,19):
 fn[float(u)]=dict(**fixed,paired=f(scene(v,'Pollen',arm=INTAKE0+u*(INTAKEN-INTAKE0))))
ro={}
for x,case,sg in itertools.product(np.arange(240.,246.1,.5),('straight','eccentric'),(-1,1)):
 checks={}
 for s in (-1,1):
  S=[]
  for u,fs in fn.items():
   dd=(RADII['Nectar']-r)*(np.array([0.,0.,1.])+s*N)
   offs=u*dd
   if case=='eccentric':
    d=np.linalg.norm(dd);a=dd/d;t=np.pi/2*(u-.5);va=np.array([0.,a[2],-a[1]])
    offs=dd/2+(d/math.sqrt(2))*math.sin(t)*a+sg*((d/math.sqrt(2))*math.cos(t)-d/2)*va
   center=np.array([x,0,r+7])+s*(r+16-7.2)*N+offs
   axle=s*M
   g=cyl(center,axle,16,16)
   S.append((u,{tag:score(g,q)for tag,q in fs.items()}))
  checks[s]=S
 mf={tag:min((rec[tag][0],str(side),u,rec[tag][1])for side,rows in checks.items()for u,rec in rows)for tag in ('Pollen','Nectar','paired')}
 print(x,case,sg,mf,flush=True)
 ro[f'{x}/{case}/{sg}']=mf
(U/'d38_first.json').write_text(json.dumps(ro,indent=2))
