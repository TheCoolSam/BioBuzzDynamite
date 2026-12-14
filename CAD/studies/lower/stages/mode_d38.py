"""Two-position, 90-degree balanced eccentrics for RAGNAR gear rails. Translated rails stay parallel."""
from gear_flat34 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base())
obs={}
for tag in RADII:
 ss=scene(v,tag);obs[tag]=atlas({n:g for n,g in ss.items() if n.startswith(('K/','Y/','P/'))},[20,-135,-12],[270,135,154])
def cam(s,u,sg):
 p,n=RADII.values()
 dd=(n-p)*(np.array([0.,0.,1.])+s*N)
 d=np.linalg.norm(dd);axis=dd/d;perp=np.array([0.,axis[2],-axis[1]])*sg
 phi=math.pi/2*(u-.5);e=d/math.sqrt(2)
 return dd/2+axis*(e*np.sin(phi))+perp*(e*np.cos(phi)-d/2),e,dd
out={}
for s,sg in itertools.product((-1,1),repeat=2):
 A=s*M;K=-s*N;F=np.column_stack(([1.,0.,0.],K,A))
 r=RADII['Pollen']
 O=np.array([144.,0.,r+7])+s*(r+16-7.2)*N
 rows=[]
 for u in np.linspace(0,1,19):
  st,e,dd=cam(s,u,sg)
  cand=[]
  for h in (21,43):
   p=O+st+A*h-2.75*K;spec=np.array([222.,26.,3.43]);b=np.abs(F)@spec/2
   g=fcl.CollisionObject(fcl.Box(*spec),fcl.Transform(F,p)),np.array([p-b,p+b])
   cand.extend((score(g,f),tag,'rail',h)for tag,f in obs.items())
  for x in SC:
   p=O+st+[x-144,0,0]
   for key,g in [('wheel',cyl(p,A,16,16)),('stud',cyl(p+20.5*A,A,4.66,47)),('gear',cyl(p+32*A,A,10.4,14))]:
    cand.extend((score(g,f),tag,key,x)for tag,f in obs.items())
  rows.append([u,min(cand),st.tolist()])
 mn=min((x[1],x[0])for x in rows)
 print(s,sg,'eccentric offset',e,'translation',dd,'worst',mn,flush=True)
 out[f'{s}/{sg}']=dict(eccentric_offset=e,full_throw=dd.tolist(),worst=mn,rows=rows)
(U/'mode_d38.json').write_text(json.dumps(out,indent=2))
