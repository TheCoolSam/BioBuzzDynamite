from fixed47_stitch import collide
from fixed46 import *
r=RADII['Nectar'];tag='Nectar';path0=path(r);z=path0[:,2]
q=atlas({n:g for n,g in scene(v,tag).items()if n.startswith(('K/','Y/','P/'))},[-42,-91,20],[47,91,166])
J=json.loads(Path('/opt/ragnar-workbench/ragnar_native_lower_dec13/direct33.json').read_text())[tag]
_,[xx,_,zz],t,p,_=J['elbow_and_throat'][0]
first=spatial(xx,zz,0.,t,p,r,squeeze=7.2)
F=[g for v in first.values() for k,g in v.items() if k in ('wheel','axle','outer_brg')]
C1=cov(r,path0,first,.713)>=1.5
out={}
for top,bot,L in ((8,8,120.),(8,16,120.),(16,16,120.)):
 rig,nums=features(r,top,bot,L,6.5);p_top,p_low=nums[:2];q0=sz[bot]['rad'];q1=sz[top]['rad']
 Z0=np.maximum(0,p_low-z);Z1=np.maximum(0,z-p_top)
 radial=np.where(z<p_low,np.hypot(r-6.5+1.5+q0,Z0)-q0,np.hypot(r-6.5+1.5+q1,Z1)-q1)
 B=(r-.5-radial)>=1.5;B &= path0[:,0]<.01
 records=[]
 for x,zz,t,a in itertools.product((-7.,-3.5,0.,3.5,7.),np.arange(77.,104.,2.),(72.,81.,90.,99.),(0.,18.,27.,36.,45.,54.,63.,72.,81.,90.)):
  s=spatial(x,zz,0.,t,a,r,squeeze=7.2)
  c=cov(r,path0,s,.713)>=1.5
  js=np.flatnonzero(c);jo=np.flatnonzero(c&C1);jp=np.flatnonzero(c&B)
  if min(len(jo),len(jp))<10 or len(js)==0 or js[-1]-js[0]+1!=len(js):continue
  yr=min(collide(g,rig)for g in s.values())
  if yr[0]<2.:continue
  m=[g for w in s.values()for k,g in w.items()if k in ('wheel','axle','outer_brg')]
  if clash(F,m):continue
  fr=min(score(g,q)for g in m)
  if fr[0]<2.:continue
  rec=dict(x=x,z=zz,theta=t,phi=a,join_before_mm=float(np.linalg.norm(path0[jo[-1]]-path0[jo[0]])),join_next_mm=float(np.linalg.norm(path0[jp[-1]]-path0[jp[0]])),clashes=yr,frame=fr)
  records.append(rec)
 records.sort(key=lambda a:-min(a['join_before_mm'],a['join_next_mm']))
 out[f'{top}/{bot}/{L}']=dict(count=len(records),top=records[:20])
 print(top,bot,L,len(records),records[:3],flush=True)
(U/'rephase48.json').write_text(json.dumps(out,indent=2))
