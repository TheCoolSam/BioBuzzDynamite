"""Upper RAGNAR paired-wheel proof attempt. Scoring balls only. Not a release.
Two powered wheels in the path plane or diagonal toward the sides, not side belts.
Use retained Y06/Y08 deck, Titan fixture and original Rhino bodies; active H12 not counted as clearance.
"""
from direct33 import *
from pathlib import Path
from scipy.linalg import norm
U=Path(__file__).parent
v=updated(base())
center=np.array([90.,248.])
Hgroups=("Rhino","Weight","Foot","Tower","Journal_")
candidates={}
def collision_A(q):
 return min((score(g,q) for g in []),default=(3.,">=3"))
def track(r):
 # simple monotonic vertical+forward route; outlet capture coordinates correspond to U31
 des=(16.,212.5)if r<40 else(7.,207.5)
 zz=np.arange(154.,des[1]+.001,.25)
 end=des[1]
 xx=des[0]*np.clip((zz-174.)/(end-174.),0,1)
 return np.column_stack([xx,np.zeros(len(zz)),zz])
def stock_parts(s):
 return (s.startswith('Y/') and any(n in s for n in ('Deck','Ring','Turn','Foot','Outer','Bolt')))or(s.startswith('H/') and s[2:].startswith(Hgroups))
def alter(X,Z,r,theta,phi,sz,sq,full=True):
 t=np.array([-np.cos(np.deg2rad(theta)),0.,np.sin(np.deg2rad(theta))])
 w=np.array([np.sin(np.deg2rad(theta)),0.,np.cos(np.deg2rad(theta))])
 n=w*np.cos(np.deg2rad(phi))+np.array([0.,1.,0.])*np.sin(np.deg2rad(phi))
 m=np.cross(t,n)
 v={}
 for s in [-1,1]:
  a=m*s
  wc=np.array([X,0.,Z])+s*(r+sz-sq)*n
  v[s]={'wheel':cyl(wc,a,sz,16.),'axle':cyl(wc+14*a,a,4.66,26.),'brg':cyl(wc+24*a,a,7.5,5.),'at':wc,'axis':a}
 return v
def cP(r,S,ap,sz):
 # Physical tire sidewalls fixed, 0.5 mm tread and 0.4 mm depth allowance;
 # one mm lateral route deviation in each direction, size-specific field holes.
 out=[]
 for v in S.values():
  c=[]
  for ym in (-1.,0.,1.):
   a=v['axis'];d=ap-v['at']+[0,ym,0];u=d@a
   radial=np.linalg.norm(d-u[:,None]*a,axis=-1); side=np.maximum(0,np.abs(u)-7.8)
   h=.442 if r<40 else .713
   c.append(np.sqrt(np.maximum(0,(r-h)**2-side**2))+(sz-.5)-radial-.4)
  out.append(np.min(c,axis=0))
 return np.minimum(*out)
def check(r,q,pt):
 rej={};cand=[]
 for X,Z,theta,phi,sz in itertools.product(np.arange(-5.,20.1,2.5),np.arange(159.,220.1,2.5),(68.,78.,90.),(0.,15.,30.,45.,55.,65.,75.,90.),(16.,24.)):
  sq=7.2 if sz==16 else 8.2
  v=alter(X,Z,r,theta,phi,sz,sq)
  cv=cP(r,v,pt,sz);j=np.flatnonzero(cv>=1.5)
  if not len(j):continue
  G=[(k,a)for s in v.values()for k,a in s.items()if k in ('wheel','axle','brg')]
  near=(3.,'>=3')
  for k,g in G:
   st=g[1][0,2]
   if st<151.2:
    near=(0.,'stator z floor '+k);break
   z=score(g,q)
   if z[0]<2.:
    near=z;break
   near=min(near,z)
  if near[0]<2:
   rej[near[1]]=rej.get(near[1],0)+1;continue
  cand.append(dict(x=X,z=Z,theta=theta,phi=phi,rad=sz,gap=near,idx=[int(j[0]),int(j[-1])],peak=float(cv.max())))
 return cand,rej
def solve(rows,p,lim,start):
 # Allow edges only with modeled overlap and no wheel/axle/bearing intersection; not CAD mounts.
 rr=[a for a in rows if abs(a['phi'])<=lim]
 for a in rr: a['parts']=[g for xx in alter(a['x'],a['z'],r,a['theta'],a['phi'],a['rad'],7.2 if a['rad']==16 else 8.2).values() for k,g in xx.items() if k in ('wheel','axle','brg')]
 rr.sort(key=lambda a:(a['idx'][1],-a['idx'][0]))
 reaches={};best=None
 for i,c in enumerate(rr):
  u,w=c['idx']
  if u<=start:wpath=[i]
  else:
   recent=[(len(pp),-rr[j]['idx'][1],j,pp)for j,pp in reaches.items()if rr[j]['idx'][1]>=u and rr[j]['idx'][1]<w and rr[j]['z']<=c['z']+1.]
   wpath=None
   for _,__,j,pp in sorted(recent):
    if all(not clash(c['parts'],rr[k]['parts']) for k in pp[-2:]):
     wpath=pp+[i];break
  if wpath:
   reaches[i]=wpath
   if best is None or (w,-len(wpath))>(rr[best[-1]]['idx'][1],-len(best)):best=wpath
 ret=[] if best is None else[{k:v for k,v in rr[i].items()if k!='parts'}for i in best]
 return dict(lim=lim,optimistic_best_z=float(p[max([a['idx'][1] for a in rr],default=0),2]),allow=len(rr),best_path=ret,end_Z=float(p[ret[-1]['idx'][1],2])if len(ret) else None)
ALL={}
for tag,r in RADII.items():
 sd=scene(v,tag);q=atlas({n:g for n,g in sd.items()if stock_parts(n)},[-85,-108,150],[85,108,281])
 pt=track(r);C,rej=check(r,q,pt)
 if not C:print('none',tag,rej,flush=True)
 # Entry contact to top of fixed R33 belt surface following own lower witness
 z=pt[:,2];R0=8.05;B=r-.5+R0-np.hypot(r-6.5+1.5+R0,np.maximum(0,z-(149.-R0)))
 start=int(np.max(np.flatnonzero(B>=1.5)))
 ans=[solve(C,pt,phi,start)for phi in (30.,45.,55.,65.,75.,90.)]
 ALL[tag]=dict(required_entry_before=float(z[start]),target=list(pt[-1]),number_fixtures=len(q),retained=[a[0]for a in q],rejections=rej,candidates=len(C),attempts=ans)
 print(tag,ALL[tag],flush=True)
(U/'paired45.json').write_text(json.dumps(ALL,indent=2))
