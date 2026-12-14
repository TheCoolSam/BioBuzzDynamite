"""R68 centerline inlet rail concept, with 2mm lateral separation from unchanged pitch-moving outlet rails."""
import numpy as np,itertools,json,sys
from pathlib import Path
U=Path(__file__).parent
sys.path.insert(0,'/opt/ragnar-workbench/ragnar_native_upper_dec13')
from u31 import vec,angle,O
B={'Pollen':(35.56,.442,1.4853389,212.5,16.),'Nectar':(45.974,.713,1.6200613,207.5,7.)}
def center(n,d,th):
 return d*vec(th) if n=='Nectar' else np.array([0.,0.])
def arc_points(R,D,n,hi,ramp):
 th=np.arange(-32.,hi+.01,.20)
 RR=R+ramp*np.clip((-24.-th)/8.,0,1)
 return O+center(n,D,.5)+RR[:,None]*vec(th)
def mode_points(n,q,Rout=115.,dout=20.7):
 th=np.arange(1.,43.01,.20)+q
 return O+center(n,dout,22+q)+Rout*vec(th)
def prox(Q,cloud,yy):
 out=np.empty(len(Q))
 for lo in range(0,len(Q),120):
  C=Q[lo:lo+120]
  q=np.linalg.norm(C[:,None,:]-cloud[None,:,:],axis=2).min(axis=1)
  out[lo:lo+120]=np.hypot(q,yy)
 return out
cache={}
for n,(r,sag,sq,ze,xe) in B.items():
 z=np.arange(147.,ze+.01,.25)
 x=np.interp(z,[147.,170.,188.,201.,ze],[0,0,0,4,xe])
 f=np.column_stack((x,z))
 a0=float(angle(np.array([xe,ze])-O))
 aq=np.linspace(a0,26.,int((26-a0)/.2)+1)
 c=O+(48+r-sq)*vec(aq)
 p=-999*np.ones((9,len(aq)));hi=p.copy()
 for i,ang in enumerate(np.linspace(-20,20,9)):
  m=mode_points(n,ang)
  p[i]=r-sag-prox(c,m,6.) # side outlet rails worst axial error ±2
  hi[i]=r-prox(c,m,2.)
 cache[n]=(f,c,aq,p,hi)
tries=[]
for R,D,hi,ramp in itertools.product(np.arange(113.,118.1,.5),np.arange(19.5,24.1,.5),(24.,26.,28.),(3.,5.,7.,9.)):
 outcomes={}
 for n,(r,sq,ssq,ze,xe) in B.items():
  f,c,aq,elo,ehi=cache[n]
  v=arc_points(R,D,n,hi,ramp)
  loc=prox(f,v,0.)
  nom=prox(c,v,0.)
  minc=r-sq-prox(c,v,2.)
  feed_int=float(np.max(r-loc));end=float(r-sq-prox(f[-1:],v,2.)[0])
  high=max(float(np.max(r-nom)),float(ehi.max()))
  both=np.maximum(minc[None,:],elo)
  mn=float(np.min(both))
  outcomes[n]=dict(feed_max_penetration=feed_int,first_capture_worst=end,minimum_overlap_for_nine_pitch_poses=mn,peak_intent=high)
 if True:
  tries.append(dict(radius=float(R),shift=float(D),angle_end=hi,pollen_soft_leadin=ramp,cases=outcomes))
tries.sort(key=lambda a:(max(max(0.,6.0-w['feed_max_penetration'])*0+max(0.,w['feed_max_penetration']-6.)+max(0.,w['peak_intent']-8.)+max(0.,1.4-w['minimum_overlap_for_nine_pitch_poses'])+max(0.,.8-w['first_capture_worst']) for w in a['cases'].values()),max(w['feed_max_penetration'] for w in a['cases'].values())))
print(len(tries),tries[:5],flush=True)
(U/'central68_witness.json').write_text(json.dumps(tries[:30],indent=2))
