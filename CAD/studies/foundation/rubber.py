"""Measure actual roller material, bore and axial access from pinned vendor solids.
Mesh support: a guaranteed-near vertex witness for every shaft phase and ball radius.
"""
from pathlib import Path
import json,numpy as np,build123d as b,os,math,hashlib,sys
from scipy.spatial import cKDTree
cache=Path('cache')
def bbox(v):return np.array([v.min(0),v.max(0)]).round(4)
def get(k):
 p=cache/(k+'.brep')
 if not p.exists():b.export_brep(b.import_step(p.with_suffix('.step')),p)
 return b.import_brep(p)
def sweep(k):
 sh=get(k);sol=sorted(sh.solids(),key=lambda x:-x.volume);print(k,len(sol),flush=True)
 dims=[];blob={}
 for i,x in enumerate(sol):
  a=x.bounding_box(optimal=False); ext=np.round([list(a.min),list(a.max)],3)
  print(i,'vol',round(x.volume,2),'bb',ext.tolist(),flush=True)
  v,f=x.tessellate(.027,.13);v=np.array([list(t)for t in v]);f=np.array(f,dtype='int32')
  step=np.ptp(v,axis=0); y=int(step.argmin()); v=v[:,[(y+2)%3,y,(y+1)%3]]
  v=v-(v.min(0)+v.max(0))/2
  r=np.hypot(v[:,0],v[:,2])
  print(y,len(v),bbox(v).tolist(),'sweep radius',r.max(),flush=True)
  dims.append(dict(index=i,vol=x.volume,axis=y,bb=ext.tolist(),sweep_vertex=r.max(),at={str(l):float(r[abs(v[:,1])<=l].max(initial=0.)) for l in [1,4,6,8,9,10,12,14,16]}))
  blob['v'+str(i)]=v;blob['f'+str(i)]=f
 np.savez('profiles/'+k+'.npz',**blob)
 R=max(d['sweep_vertex']for d in dims)
 v=blob['v'+str(np.argmax([d['sweep_vertex']for d in dims]))]
 # For contact calculations the tire surface is at least as close as a named material point.
 # Measure ideal smooth-OD support loss against actual vendor mesh vertices vs axial position.
 u=v[np.hypot(v[:,0],v[:,2])>R-1.0]
 ang=np.linspace(0,math.tau,1440,endpoint=False)
 d={}
 for radius in [35.56,45.974]:
  dist=radius+R
  for y in np.arange(0.,25.1,1.):
   D=np.c_[dist*np.cos(ang),np.full(len(ang),y),dist*np.sin(ang)]
   t=cKDTree(u).query(D)[0]
   d[f'{radius}_{y:.0f}']=[round(v,5) for v in [t.min()-radius,t.mean()-radius,t.max()-radius]]
  print('loss',radius,[d[f'{radius}_{j}'][-1] for j in [0,4,6,8,10,12,14,16,18,20]],flush=True)
 Path('profiles/'+k+'.json').write_text(json.dumps(dict(dims=dims,loss=d),indent=1))
if __name__=='__main__':
 Path('profiles').mkdir(exist_ok=True)
 for k in sys.argv[1:]:sweep(k)
