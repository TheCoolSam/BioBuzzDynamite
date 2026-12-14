"""RAGNAR V2 quantitative opposed roller overlaps. Distances mm. All shaft phase strip witnesses.
The sag allowance is a radial rim sensitivity for the ball holes. It does not make a hole solid, predict force or prove friction.
"""
import numpy as np,math,itertools,json,functools
from pathlib import Path
ref=json.loads(Path('tire01.json').read_text())
balls={k:round(v['radius'],5)for k,v in ref['balls'].items()}
SAG={k:v['sag']for k,v in ref['balls'].items()}
@functools.lru_cache(None)
def lookup(name,R,reserve=1.5,diam=0.,add=.15,pad=.15):
 # d_max threshold is conservative for the entire nearest 0.10 axial bin ± (pad + 0.05).
 r=balls[name]-SAG[name]-reserve-diam/2
 y,w,loss,alpha=np.array(ref[str(round(2*R))][0]['strips']).T
 b=R-loss
 B=b-(R+.002)*(1.-np.cos(alpha))
 off=np.arange(-30.,30.001,.10)
 q=(abs(y[None,:]-off[:,None])+w[None,:]+pad+.0500001)**2
 val=np.where(q<r**2+B**2-b**2, B+np.sqrt(np.maximum(0.,r**2+B**2-b**2-q)),-1000.)
 return np.max(val,1)-add
def reach(name,R,u,reserve=1.5,diam=0.,add=.15,pad=.15):
 data=lookup(name,R,reserve,diam,add,pad)
 k=(np.asarray(u)*10).round().astype(int)+300
 return np.where(abs(u)<=30.,data[np.clip(k,0,len(data)-1)],-1000.)
def limits(name,R,squeeze,ax=0.,err=2.,res=1.5,diam=0.,rad=.15,run=.15):
 r=balls[name]
 a=np.minimum(reach(name,R,ax+err,res,diam,rad,run),reach(name,R,ax-err,res,diam,rad,run))
 return np.sqrt(np.maximum(0.,a*a-(r+R-squeeze+err)**2))*(a>0.)
def hoodset(name,p,comp=4.,s=None):
 # H12 geometry in the yaw frame, recovered 4 x 24 mm idlers and 96 mm Rhino.
 r=balls[name];base=115.12;u=base*np.cos(np.radians([-19.5,-6.5,6.5,19.5]));w=base*np.sin(np.radians([-19.5,-6.5,6.5,19.5]))
 a=48+r;b=12+r
 shift=lambda d:np.max(np.sqrt((d+60)**2-w*w)-u)
 x=shift(2*r-comp) if s is None else shift(71.12-4)+s
 assert abs(shift(71.12-4)-shift(91.948-4)+21.697676807541384)<1.e-7
 u=u+x;th=np.radians(25.5+p)
 q=np.c_[90-u*np.cos(th)+w*np.sin(th),248+u*np.sin(th)+w*np.cos(th)]
 rho=np.hypot(u,w);beta=np.arctan2(w,u)+th
 def engage(opp=0.,driver=0.):
  aa=a-driver;bb=b-opp
  c=(aa*aa+rho*rho-bb*bb)/(2*aa*rho)
  i=np.where(c<=1.,beta-np.arccos(c.clip(-1.,1.)),np.inf)
  angle=np.min(i)
  return np.array([90-aa*np.cos(angle),248+aa*np.sin(angle)]) if np.isfinite(angle) else np.array([np.nan,np.nan])
 return q,engage
def view():
 for name,r in balls.items():
  print(name,r,'nominal minimum upper and lower contact half-heights, 1.5 residual + hole allowance, 0.15 radial and axial')
  for err in (0.,1.,1.5,2.,3.):
   print(err,'u32 at x0',np.round([limits(name,16,ds,0.,err)for ds in (6.5,7.,7.25,7.5)],2),'u48 at x8',np.round([limits(name,24,ds,8.,err)for ds in(10.,10.75,11.0,11.5,12.)],2))
  for p in (-20.,0.,20.):
   c,e=hoodset(name,p);print('pitch',p,'tangent',np.round(e(),2),'handover',np.round(e(1.4,1.4),2),'peak',np.round(e(1.95,1.95),2))
if __name__=='__main__':view()

