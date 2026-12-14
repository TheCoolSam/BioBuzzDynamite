"""RAGNAR short paired conveyor + stationary-entry/moving-exit analytical screen."""
import numpy as np,math,itertools,json
from pathlib import Path
B={'Pollen':(35.56,.442),'Nectar':(45.974,.713)}
O=np.array([90.,248.])
def vec(a):
 a=np.radians(a)
 return np.array([-np.cos(a),np.sin(a)]).T
def angle(v):return np.degrees(np.arctan2(v[...,1],-v[...,0]))
def rail_dist(pos,R,lo,hi,center,axial,dy):
 d=pos-center
 a=np.clip(angle(d),lo,hi)
 xy=np.linalg.norm(d-R*vec(a),axis=-1)
 return np.hypot(xy,abs(axial-dy))
def range_comp(Q,d,lo,hi,mid,y):
 P=[]
 for n,(r,sag) in B.items():
  ix=np.linspace(lo,hi,401)
  center=(d*vec(mid)if n=='Nectar' else np.zeros(2))
  C=O+(48+r-1.4)*vec(ix)
  p=rail_dist(C,Q,lo-180,hi+180,O+center,y,-2.)
  b=rail_dist(C,Q,lo-180,hi+180,O+center,y,+2.)
  P.append([float(np.min(r-sag-p)),float(np.max(r-b))])
 return P
def pick(lo,hi,y):
 best=None
 for Q in np.arange(105,119,.1):
  for d in np.arange(20,25,.1):
   w=range_comp(Q,d,lo,hi,(lo+hi)/2,y)
   low=min(k[0]for k in w);up=max(k[1]for k in w)
   if low>=1.7 and (best is None or up<best[0]):
    best=(up,Q,d,w)
 return best
def hard(a,R,M,sq,Z):
 n,r,sag=a;state={}
 theta=np.r_[np.linspace(-32,-24,64,endpoint=False),np.linspace(-24,25,260)]
 RR=np.r_[np.linspace(R[0]+9.,R[0],64,endpoint=False),np.full(260,R[0])]
 f=O+RR[:,None]*vec(theta)+(M[0]*vec(.5)if n=='Nectar' else 0)
 po=np.linspace(1,43,227)
 for pitch in (-20.,0.,20.):
  g=O+R[1]*vec(po+pitch)+(M[1]*vec(22+pitch)if n=='Nectar' else 0)
  zz=np.arange(155,225.01,.5);xx=np.arange(-3.,26.0,.25)
  pos=np.stack(np.meshgrid(xx,zz),-1).reshape(-1,2)
  u=np.hypot(r-sq+2+14.25,np.maximum(0,pos[:,1]-Z))-14.25+.2
  transport=r-sag-np.hypot(u,np.maximum(0,abs(pos[:,0]-6)-4.25))
  dist=lambda v,Y:np.min(np.sqrt(((pos[:,None,:]-v[None,:,:])**2).sum(-1)+Y**2),axis=1)
  u2=np.max([r-dist(v,Y-2) for v,Y in [(f,15.),(g,4.)]],axis=0)
  drv=r+48-np.linalg.norm(pos-O,axis=-1)
  allowed=((u2<=6.)&(drv<=4.)&(transport>=1.5)).reshape(len(zz),len(xx))
  ready=(((r-dist(f,17)-sag)>=1.5)&(drv>=1.4)).reshape(len(zz),len(xx))
  trial=np.zeros(len(xx),bool);trial[np.argmin(abs(xx))]=True
  succ=None;out=[];hist=[]
  for i,z in enumerate(zz):
   pad=np.pad(trial,(3,3),constant_values=False)
   trial=np.any(np.stack([pad[j:j+len(trial)] for j in range(7)]),axis=0)&allowed[i]
   hist.append(trial.copy())
   reach=np.where(trial)[0]
   out.append([z,(float(xx[reach[0]]),float(xx[reach[-1]]))if len(reach)else []])
   can=np.flatnonzero(trial&ready[i])
   if len(can):
    succ=(round(float(xx[can[len(can)//2]]),3),float(z),i);break
   if not len(reach):break
  path=[]
  if succ:
   u=np.argmin(abs(xx-succ[0]))
   for i in range(succ[2],-1,-1):
    ix=np.flatnonzero(hist[i]);u=ix[np.argmin(abs(ix-u))];path.append([float(xx[u]),float(zz[i])])
  state[pitch]=dict(match=succ,last=out[-1],path=path[::-1])
 return state
if __name__=='__main__':
 p=pick(-24,25,15);q=pick(1,43,4)
 print('optimized stationary and moving nominal profiles',p,q,flush=True)
 R=(p[1],q[1]);M=(p[2],q[2]);out={}
 for n,(r,sag) in B.items():
  d=hard((n,r,sag),R,M,6.,222.5)
  print(n,{k:(v['match'],v['last'])for k,v in d.items()},flush=True);out[n]=d
 Path(__file__).with_name('u31.json').write_text(json.dumps(dict(radii=R,size_stroke=M,analytical_coverage=out,optimizing_contact=[p,q]),indent=2))
