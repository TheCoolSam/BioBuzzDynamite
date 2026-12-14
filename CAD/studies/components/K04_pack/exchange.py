from pathlib import Path
import os,json,hashlib
import numpy as np
from functools import lru_cache
from math import pi,cos,sin
import fcl
from itertools import product
root=Path(__file__).resolve().parent
spec={'K':Path(os.environ.get('K2_DISPLAY','/tmp/rgn_k03')),'Y':Path(os.environ.get('Y6_DISPLAY','/tmp/rgn_y06')),'P':Path(os.environ.get('P12_DISPLAY','/tmp/rgn_p12'))}
db={k:json.load(open(p/'parts.json')) for k,p in spec.items()};lib={k:np.load(p/'display.npz',allow_pickle=False)for k,p in spec.items()}
def add(dbkey,dir):
 db[dbkey]=json.load(open(dir/'parts.json'));lib[dbkey]=np.load(dir/'display.npz',allow_pickle=False);spec[dbkey]=dir
def fingerprint():
 return {k:{n:hashlib.sha256((p/n).read_bytes()).hexdigest() for n in ('parts.json','display.npz')} for k,p in spec.items()}
def unit(k):return db[k[0]][k[2:]]
def bounds(k,pose='Stowed'):
 v=unit(k);return np.array(v[pose+'_bounds' if k[0]=='P' else 'bounds'])
def trans(k,pose='Stowed'):
 v=unit(k);return np.asarray(v[pose] if k[0]=='P' else v['M'])
def mesh(k):
 v=unit(k);return raw(k[0],v['id'])
@lru_cache(None)
def raw(tag,j):
 d=lib[tag]
 return d['v'+str(j)],d['f'+str(j)]
def pts(k,pose='Stowed'):
 m=trans(k,pose);return mesh(k)[0]@m[:,:3].T+m[:,3]
def dist(a,b):
 o=fcl.DistanceResult();r=fcl.DistanceRequest(enable_nearest_points=True)
 val=fcl.distance(a,b,r,o)
 return round(val,5)
@lru_cache(None)
def model(tag,ids):
 p,f=raw(tag,ids)
 o=fcl.BVHModel();o.beginModel(len(f),len(p));o.addSubModel(p.astype(np.float64),f.astype(np.int32));o.endModel();return o
@lru_cache(None)
def item(k,pose='Stowed'):
 v=unit(k);M=trans(k,pose)
 return fcl.CollisionObject(model(k[0],v['id']),fcl.Transform(np.ascontiguousarray(M[:3,:3]),np.ascontiguousarray(M[:3,3])))
def keys(groups='KYP'):return [g+'_'+k for g in groups for k in db[g]]
def probe(x,y,z,s,r=3.85,L=110.):
 M=np.array([[1.,0.,0.],[0.,0.,s],[0.,-s,0.]])
 return fcl.CollisionObject(fcl.Cylinder(r,L),fcl.Transform(M,np.array([x,y+s*L/2,z])))
def pr(k,driver,box,pose='Stowed',exclude=()):
 q=[]
 for sk in keys():
  if sk==k or sk.startswith(exclude):continue
  b=bounds(sk,pose)
  if np.min(np.minimum(box[1],b[1])-np.maximum(box[0],b[0]))< -5:continue
  q.append([dist(driver,item(sk,pose)),sk])
 return sorted(q)
def ck(k,pose='Stowed',exclude=(),r=3.85):
 v=unit(k);p,q=bounds(k,pose)
 x=(p[0]+q[0])*.5;z=(p[2]+q[2])*.5
 s=1 if p[1]>0 else -1
 y=q[1] if s==1 else p[1]
 d=probe(x,y+.02*s,z,s,r)
 a=np.array([[x-r,min(y,y+110*s),z-r],[x+r,max(y,y+110*s),z+r]])
 hit=pr(k,d,a,pose,exclude)
 return dict(origin=[x,y,z],diameter=2*r,near=hit[:5],blocked=[x[1] for x in hit if x[0]<.01])
def audit():
 out={}; mounts={}
 for pose in ['Stowed','Pollen','Nectar']:
  out[pose]={k:ck(k,pose,r=4.5) for k in keys('P') if k.endswith('Outer') and 'Truss' in k}
  print('tools',pose,[(k,d['near'][:2]) for k,d in out[pose].items()],flush=True)
 driver=['Y_'+k for k in db['Y'] if '_Side' in k]
 bare=('K_Guard','K_REV','K_FL_wheel','K_FR_wheel','K_RL_wheel','K_RR_wheel','K_FL_hub','K_FR_hub','K_RL_hub','K_RR_hub')
 brackets={k:ck(k,exclude=bare)for k in driver}
 fix={k:ck(k,exclude=bare) for k in keys('K') if '_mountbolt' in k}
 print('brackets',[(k,r['blocked'],r['near'][:1]) for k,r in brackets.items()],flush=True)
 print('mounts',[(k,r['blocked'],r['near'][:1]) for k,r in fix.items()],flush=True)
 seps={}
 for side in ['L','R']:
  pairs=[('K_R'+side+'_barrel',v)for v in ['K_Rail'+side+'0_I1','K_F'+side+'_barrel','Y_G'+side+'R','K_Rail'+side+'0_I0','K_Inner_'+side]]
  pairs.extend([('K_R'+side+'_pinion','K_R'+side+'_bridge'),('K_R'+side+'_hub','K_Inner_'+side),('K_R'+side+'_wheel','K_Guard_'+side)])
  for a,b in pairs:seps[a+' to '+b]=dist(item(a),item(b))
 print(seps,flush=True)
 dat=dict(hash=fingerprint(),intake=out,side_brackets=brackets,drive_blocks=fix,excluded_for_side_drivers=bare,mesh_separations_mm=seps)
 json.dump(dat,open('service.json','w'),indent=1)
if __name__=='__main__':audit()
