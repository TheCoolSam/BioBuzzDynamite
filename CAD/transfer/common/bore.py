"""R98 neutral-pose comparison: radial distance to retained CAD meshes by depth."""
from pathlib import Path
import csv,numpy as np,json,gc
import fcl
from cadbank import BANK,points,verts,loadjson
def values(k):
 p=Path("/opt/ragnar-workbench/staging/ragnar_r94_astra/derivatives")/(k+".npz")
 if p.exists():
  with np.load(p) as q:return q["v"],q["f"]
 return verts(k)
S=Path('/opt/ragnar-workbench/staging/ragnar_r94_astra/assembly98.csv')
with S.open() as f: rows=list(csv.DictReader(f))
rows=[r for r in rows if not r['name'].startswith(('F/','R/'))]
z=[42.,60.,76.,92.,104.,112.,124.,136.,148.,152.,155.43,164.,176.,188.,200.,212.,224.,236.,248.,260.,272.]
levels=[dict(z_mm=[a,b],sampled_clear_radius_mm=80.,limiting_mesh=None,comparisons=0) for a,b in zip(z,z[1:])]
metadata={}
for pre in set(r['key'].rsplit('_',1)[0]for r in rows):
 p=BANK/(pre+'_components.json')
 if p.exists():metadata.update(loadjson(p))
for i,r in enumerate(rows):
 k=r['key'];t=np.array([float(x)for x in r['4x4 row-major pose mm'].split()]).reshape(4,4)
 if k in metadata:a,b=np.array(metadata[k]['bounds'])
 else:
  v,_=values(k);a=v.min(0);b=v.max(0);del v
 c=(a+b)/2;d=abs(t[:3,:3])@((b-a)/2);c=points(c,t);lo=c-d;hi=c+d
 radlo=np.linalg.norm(np.maximum(0,np.maximum(lo[:2],-hi[:2])))
 todo=[o for o in levels if lo[2]<=o['z_mm'][1] and hi[2]>=o['z_mm'][0] and radlo<o['sampled_clear_radius_mm']]
 if not todo:continue
 v,f=values(k);m=fcl.BVHModel();m.beginModel(len(f),len(v));m.addSubModel(points(v,t).astype(float),f);m.endModel();g=fcl.CollisionObject(m)
 for o in todo:
  L=max(.02,radlo-.001);H=o['sampled_clear_radius_mm']
  za,zb=o['z_mm']; mid=.5*(za+zb)
  def hit(rad):
   probe=fcl.CollisionObject(fcl.Cylinder(rad,zb-za),fcl.Transform(np.array([0.,0.,mid])))
   return fcl.collide(probe,g,fcl.CollisionRequest(num_max_contacts=1),fcl.CollisionResult())
  o['comparisons']+=1
  if not hit(H): continue
  for _ in range(12):
   p=(L+H)/2
   if hit(p):H=p
   else:L=p
  o.update(sampled_clear_radius_mm=float(L),limiting_mesh=r['name'])
 del g,m,v,f
 if i%12==0:gc.collect()
print(len(rows),'retained manifest placements')
for o in levels:print(o,flush=True)
(Path(__file__).parent/'bore.json').write_text(json.dumps(dict(source='R98 Pollen-down start, pitch -20, CAD approximation. Only previous throat belts (F/) and receiver rollers (R/) removed. Mesh contact, not proof of exact BREP clearance; capped at R80.',placements=len(rows),sections=levels),indent=2))
