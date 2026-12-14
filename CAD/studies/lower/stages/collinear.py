from direct33 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base())
out={}
for tag,r in RADII.items():
 d0=scene(v,tag);q=atlas({n:g for n,g in d0.items() if n.startswith(('K/','Y/','P/'))},[-48.,-100.,-3.],[290.,100.,198.])
 old=json.loads((D/'direct33.json').read_text())[tag]['elbow_and_throat']
 pt=path(r);hole=.442 if tag=='Pollen'else .713
 for pitch,count in [(33.6,7),(34,7),(35.2,7),(38.4,6),(38.4,7)]:
  st=[(float(x),r+7,0.,68.)for x in 246-pitch*np.arange(count)]
  st += [(xx,zz,t,p)for _,[xx,_,zz],t,p,_ in old]
  rows=[]
  for x,z,t,p in st:
   check=record(r,pt,0,z,q,phi=p,theta=t,hole=hole) if x==0 else record(r,pt,x,z,q,phi=p,theta=t,hole=hole)
   rows.append(check)
  bad=[]
  for i,(a,b) in enumerate(zip(rows,rows[1:])):
   if a is None or b is None:bad.append([i,'failed station'])
   elif a[4][1]<b[4][0]:bad.append([i,'lost control',np.linalg.norm(pt[a[4][1]]-pt[b[4][0]])])
   elif clash(a[-1],b[-1]):bad.append([i,'rigid closest adjacent station'])
  k=f'{tag}/{pitch}/{count}'
  out[k]=dict(bad=bad,stations=st, min_adjacent_samples=min((0 if a is None or b is None else a[4][1]-b[4][0]) for a,b in zip(rows,rows[1:])), last_flat_nip=st[count-1][0])
  print(k,bad,out[k]['min_adjacent_samples'], flush=True)
(U/'collinear.json').write_text(json.dumps(out,indent=2))
