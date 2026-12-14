"""Fit feed centerline to a stationary, seated inlet guide: no open/insert/reclose. No manufacture."""
import numpy as np,itertools,json,sys
from pathlib import Path
U=Path(__file__).parent
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_u45')
sys.path.insert(0,'/opt/ragnar-workbench/ragnar_native_upper_dec13')
from pair_util57 import *
from u31 import vec,angle,O
U=Path(__file__).parent
modes={'Pollen':(35.56,212.5,16.,1.48534,118.),'Nectar':(45.974,207.5,7.,1.62006,114.)}
def core(r,S,P,rad):
 u=[]
 for a in S.values():
  w=a['axis'];v=P-a['at'];z=v@w
  rho=np.linalg.norm(v-z[:,None]*w,axis=1)
  u.append(np.hypot(np.maximum(0,rho-(6. if rad==16 else 9.)),np.maximum(0,np.abs(z)-8.))-r)
 return np.min(u,axis=0)
def clear(P,g,ay):
 V=np.full(len(P),np.inf)
 for k in range(0,len(P),900):
  U=P[k:k+900]
  R=np.linalg.norm(U[:,None,[0,2]]-g[None,:,:],axis=2).min(axis=1)
  V[k:k+900]=np.hypot(R,ay)
 return V
def path(n,r,ze,xe,sq,T):
 z=np.arange(150.,ze+.01,.5);x=np.arange(-3.,29.01,.5)
 az,ax=np.meshgrid(z,x,indexing='ij');X=np.stack((ax.ravel(),np.zeros(az.size),az.ravel()),axis=-1)
 ang0=float(angle(np.array([xe,ze])-O));ang=np.arange(ang0,28.01,.25)
 link=O+(r+48-sq)*vec(ang);CX=np.column_stack((link[:,0],np.zeros(len(link)),link[:,1]))
 R0=alter(0.,169.,r,90.,0.,16.,7.2);R1=alter(7.,200.,r,T,45.,24.,8.)
 F0=np.where(core(r,R0,X,16)>=2,cP(r,R0,X,16),-100)
 F1=np.where(core(r,R1,X,24)>=2,cP(r,R1,X,24),-100)
 fixed=np.maximum(F0,F1)>=1.5
 fixed&=(r+48-np.linalg.norm(X[:,[0,2]]-O,axis=1)<=4.)
 c=cP(r,R1,CX,24.)
 return z,x,X,ang,CX,fixed.reshape(len(z),len(x)),c
def reach(z,x,allowed,endx):
 b=np.zeros(len(x),bool);b[np.argmin(abs(x))]=True
 hist=[]
 for row in allowed:
  k=np.pad(b,2,constant_values=False)
  b=np.any([k[i:i+len(b)]for i in range(5)],axis=0)&row
  hist.append(b.copy())
  if not b.any():return None
 ix=np.flatnonzero(b)
 if not len(ix):return None
 i=ix[np.argmin(abs(x[ix]-endx))]
 if abs(x[i]-endx)>.65:return None
 out=[]
 for j in range(len(z)-1,-1,-1):
  ids=np.flatnonzero(hist[j]);i=ids[np.argmin(abs(ids-i))]
  out.append([float(x[i]),float(z[j])])
 return out[::-1]
ALL={}
for n,(r,ze,xe,sq,T) in modes.items():
 z,x,Q,ang,CX,f,c=path(n,r,ze,xe,sq,T)
 tries=[]
 for y,r0,st,tail in itertools.product((9.,14.,18.,20.,22.,24.,26.,28.,30.,33.),np.arange(97.,122.1,1.),(-27.,-24.,-21.,-18.,-15.,-12.),(1.5,3.)):
  # For Nectar permit different radius and lane so hardware needs mode motion; same physical pieces not yet proven.
  if n=='Nectar':r0+=17.
  th=np.arange(st,25.01,1.)
  hc=O+r0*vec(th)
  v=np.vstack((hc,hc+tail*vec(th),hc+2*tail*vec(th)))
  L=r-(.442 if n=='Pollen'else .713)-clear(CX,hc,y+1.)
  H=r-clear(CX,hc,max(0,y-1.))
  if np.any(np.maximum(L,c)<1.5) or np.max(H)>6.:continue
  Ix=np.flatnonzero(np.minimum(L,c)>=1.5)
  if len(Ix)<5:continue
  d=r-clear(Q,v,max(0,y-1.)).reshape(len(z),len(x))
  prm=f&(d<=5.)
  A=reach(z,x,prm,xe)
  if A is None:continue
  ir=np.array([np.argmin(abs(x-v[0]))for v in A]);worst=max(d[i,k]for i,k in enumerate(ir))
  e=dict(guideY=y,radius=float(r0),start=st,max_loaded_intrusion=float(worst),overlap_deg=float(ang[Ix[-1]]-ang[Ix[0]]),max_arc_int=float(np.max(H)),end=A[-1],path=A[::4]+[A[-1]])
  tries.append(e)
 tries.sort(key=lambda a:(a['max_loaded_intrusion'],-a['overlap_deg']))
 print(n,'passes',len(tries),tries[:2],flush=True)
 ALL[n]=tries[:40]
(U/'path70.json').write_text(json.dumps(ALL,indent=2))
