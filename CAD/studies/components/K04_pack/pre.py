"""Correlate 3D pull-side driver clearance with assembly order. Isolated mesh fixtures; no fingers, motion or stress implied."""
import exchange as e
from itertools import product
from pathlib import Path
import json,os,numpy as np,fcl
K=Path(os.environ.get('K_REPLAY','/tmp/rgn_k03/verified'))
e.add('H',Path(os.environ.get('H09_DISPLAY',str(K/'exchange'/'H'))))
DATA=json.load(open(K/'K03'/'dims.json'))
C={k:v['after'] for k,v in json.load(open('sweep.json'))['clock_patch'].items()}
def clock():
 for k,v in C.items():
  x=e.db['K'][k];x['M']=v[:3]
  p=e.pts('K_'+k)
  x['bounds']=[p.min(0).tolist(),p.max(0).tolist()]
 e.item.cache_clear()
def tools():
 x={}
 for n,entry in DATA['tools'].items():
  c,v,r=entry
  if n.startswith('REV_') and '_nut' in n:r=4.5;L=20.
  else:L=105.
  x['K_'+n]=(c,v,r,L)
 for k in e.keys('YP'):
  if k.startswith('P_') and 'Truss' in k and 'Outer' in k:r=4.5
  elif k[:3]=='Y_G' and ('_Side'in k or '_Top'in k):r=3.85
  else:continue
  b=e.bounds(k);p=b.mean(0)
  i=2 if '_Top'in k else 1;s=np.sign(p[i])
  p[i]=b[int(s>0),i]
  x[k]=(p.tolist(),(np.eye(3)[i]*s).tolist(),r,105.)
 return x
def driver(c,v,r,L):
 n=np.array(v,dtype=float);n/=np.linalg.norm(n)
 u=np.cross(n,[0,0,1.]) if abs(n[2])<.95 else np.cross(n,[0.,1.,0.])
 u/=np.linalg.norm(u);w=np.cross(n,u)
 mat=np.array([u,w,n]).T
 c=np.array(c)+.04*n;m=c+.5*L*n
 obj=fcl.CollisionObject(fcl.Cylinder(r,L),fcl.Transform(np.ascontiguousarray(mat),np.ascontiguousarray(m)))
 extent=.5*L*np.abs(n)+r*np.sqrt(np.maximum(1-n*n,0.))
 return obj,np.stack((m-extent,m+extent))
def run():
 boxes={k:e.bounds(k) for k in e.keys('KYPH')}
 keys=list(boxes)
 bx=np.asarray(list(boxes.values()))
 out={}
 for k,(c,v,r,L) in tools().items():
  obj,b=driver(c,v,r,L);filt=np.flatnonzero((np.minimum(bx[:,1],b[1])-np.maximum(bx[:,0],b[0])>=-.7).all(1))
  vals=sorted((e.dist(obj,e.item(keys[j])),keys[j])for j in filt if keys[j]!=k)
  hits=[n for d,n in vals if d<=.001]
  alt=[]
  if hits and r<4.5 and not k.startswith('K_REV'):
   tip=driver(c,v,2.2,L)[0]
   alt=[n for n in hits if e.dist(tip,e.item(n))<.001]
  out[k]=dict(c=c,v=v,r=r,L=L,hit=hits,slim_hit=alt,near=[(d,n)for d,n in vals if .001<d<=.7])
 return out
def main():
 arr={}
 for key in ['K03','K03B']:
  if key=='K03B':clock()
  arr[key]=run()
  print(key,'n',len(arr[key]),'hits',sum(bool(d['hit'])for d in arr[key].values()),flush=True)
  for k,d in arr[key].items():
   if not d['hit']:continue
   if key=='K03B' and d['hit']==arr['K03'][k]['hit']:continue
   print(k,*d['hit'],' >> ',*d['slim_hit'],flush=True)
 result=dict(source=e.fingerprint(),caveat='K03B changes only the four bare motor case poses. No wires, harnesses, transfer, flags, ramp or other unmodeled parts included. Nominal triangles in starting pose.',tools=arr)
 Path('driver_study.json').write_text(json.dumps(result,indent=1))
if __name__=='__main__':main()
