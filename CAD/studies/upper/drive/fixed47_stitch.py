from fixed46 import *
from pathlib import Path
D33=Path('/opt/ragnar-workbench/ragnar_native_lower_dec13/direct33.json')
J=json.loads(D33.read_text())
def collide(W,env):
 closest=(3.,'>=3')
 for j,a in W.items():
  if j in ('at','axis'): continue
  for k,(g,b) in env.items():
   C,B=a
   if sep(B,b)>closest[0]:continue
   d=gap(C,g)
   if d<closest[0]:closest=(d,f'{j}/{k}')
 return closest
A={}
for tag,r in RADII.items():
 cases={}
 path0=path(r)
 for top,bot,L in ((8,8,120.),(8,16,120.),(16,8,120.),(16,16,120.),(16,16,150.),(8,8,180.)):
  rig,nums=features(r,top,bot,L,6.5)
  # position of center along existing vertical section; not actual test load.
  z=path0[:,2];p_top,p_low=nums[:2];q0=sz[bot]['rad'];q1=sz[top]['rad']
  Z0=np.maximum(0,p_low-z);Z1=np.maximum(0,z-p_top)
  radial=np.where(z<p_low,np.hypot(r-6.5+1.5+q0,Z0)-q0,np.hypot(r-6.5+1.5+q1,Z1)-q1)
  belt=(r-.5-radial)>=1.5; belt &=path0[:,0]<.01
  mm=np.flatnonzero(belt); rows=[];rg=[]
  for i,(_, [xx,_,zz],theta,phi,_)in enumerate(J[tag]['elbow_and_throat']):
   W=spatial(xx,zz,0.,theta,phi,r,squeeze=7.2)
   wg=min(collide(g,rig)for g in W.values())
   C=cov(r,path0,W,.442 if r<40 else .713)
   idx=np.flatnonzero(belt&(C>=1.5))
   overlap=0. if len(idx)<2 else float(path0[idx[-1],2]-path0[idx[0],2])
   rows.append(dict(stage=i+1,origin=[xx,zz],current_clearance=wg,overlap_Z=overlap))
   # Only the centered final lift may be removed and replaced; require first and second rigid clearance.
  ok=not any(v['current_clearance'][0]<2 for v in rows[:2]) and rows[1]['overlap_Z']>1.5
  V=dict(hardware=[top,bot,L],usable_after_second=ok,first_fixed_contact_Z=float(z[mm[0]]),last_fixed_contact_Z=float(z[mm[-1]]),retained_stage_checks=rows)
  cases[f'{top}/{bot}/{L}']=V; print(tag,V,flush=True)
 A[tag]=cases
(U/'fixed47_stitch.json').write_text(json.dumps(A,indent=2))
