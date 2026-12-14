from direct33 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base())
out={}
for tag,r in RADII.items():
 d0=scene(v,tag);q=atlas({n:g for n,g in d0.items() if n.startswith(('K/','Y/','P/'))},[-48.,-100.,-3.],[290.,100.,198.])
 old=json.loads((D/'direct33.json').read_text())[tag]['elbow_and_throat']
 pt=path(r);hole=.442 if tag=='Pollen'else .713
 th=INTAKE0 if tag=='Pollen' else INTAKEN
 x0,y0,zi=bank(th)
 xe=np.arange(303.,217.,-.10)
 ze=r+7.*np.clip((282.-xe)/22.,0.,1.)
 e=np.column_stack((xe,np.zeros(len(xe)),ze))
 work=[]
 for ym in (-1.,0.,1.):
  rel=e-[x0,-ym,zi]
  eff=np.sqrt(np.maximum(0,(r-hole)**2-np.maximum(0,abs(rel[:,1])-7.8)**2))
  work.append(eff+23.5-np.hypot(rel[:,0],rel[:,2])-.4)
 intake=np.min(work,axis=0)
 for (pitch,start) in itertools.product((33.6,35.2),np.arange(240.,260.1,.5)):
  count=7
  st=[(float(x),r+7,0.,68.)for x in start-pitch*np.arange(count)]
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
  geometry=spatial(start,r+7.,0.,0.,68.,r,squeeze=7.2)
  ent=xe[np.minimum(cov(r,e,geometry,hole),intake)>=1.5]
  if len(ent)==0:bad.append(['entry','no engagement'])
  k=f'{tag}/{pitch}/{start}'
  out[k]=dict(bad=bad,stations=st, min_adjacent_samples=min((0 if a is None or b is None else a[4][1]-b[4][0]) for a,b in zip(rows,rows[1:])), last_flat_nip=st[count-1][0],entry_overlap_mm=float(np.ptp(ent)) if len(ent)>1 else 0.)
  if not bad: print(k,out[k]['entry_overlap_mm'],out[k]['min_adjacent_samples'],flush=True)
(U/'start_search.json').write_text(json.dumps(out,indent=2))
