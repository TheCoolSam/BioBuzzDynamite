"""Quantitative, clean-room screens around Astra's actual H12/Y06 BREP fixtures.
Cassettes envelope screen, not a release. x+ forward, z up; shaft direction x.
"""
from pathlib import Path
import sys,os,math,json,itertools,functools,numpy as np
a=Path(os.environ.get('RAGNAR_ASTRA','/opt/ragnar-workbench/staging/ragnar_9225_dec13'));sys.path.insert(0,str(a))
sys.path.insert(0,str(Path(os.environ.get('RAGNAR_RESTORED',str(Path(__file__).resolve().parent.parent/'ragnar_restored_p20')))/'lib'))
from xc_scan import base,atlas,pairs_list,qa,qb
os.chdir(Path(__file__).resolve().parent)
from gauge01 import hoodset,balls,SAG
def kit(x,y,z0,z1,R,W,s):
 y*=s;h=z1-z0;Z=(z0+z1)/2
 q={f'pulley{j}':qa(x,y,z,R,W)for j,z in enumerate((z0,z1))}
 for j,z in enumerate((z0,z1)):
  q['shaft'+str(j)]=qa(x+4,y,z,4.1,W+16)
  q['brg'+str(j)]=qa(x+W/2+5,y,z,7.,6.)
  q['lock'+str(j)]=qa(x+W/2+10,y,z,6.,3.)
 # Belt surface is smooth on the outside; captive pressure bar supports inner span behind belt.
 for side in (-1,1):
  q['loop'+str(side)]=qb(x,y+side*R,Z,W,3,h)
 q['backer']=qb(x,y-s*(R-3),Z,W-1.,4.,h-2*R)
 q['rail']=qb(x+W/2+5,y+s*5.,Z,5.,18.,h+22)
 return q
def path(name,pitch):
 r=balls[name];rr=48+r-1.4;_,engage=hoodset(name,pitch)
 x,z=engage(1.4,1.4)
 az=np.arctan2(z-248.,90.-x)
 xx=90.-rr*np.cos(np.linspace(-.42,az,120))
 zz=248.+rr*np.sin(np.linspace(-.42,az,120))
 # Vertical centered rise, then lean into the Rhino entry. Enforce body control all the way
 # to four additional mm downstream of specified positive hood engagement.
 th=az+4/rr;xx2=90.-rr*np.cos(th);zz2=248.+rr*np.sin(th)
 xe,ze=xx[0],zz[0]
 return np.vstack([np.c_[np.zeros(40),np.linspace(155.,ze-18.,40)],np.c_[np.linspace(0,xe,40),np.linspace(ze-18,ze,40)],np.c_[xx,zz],np.c_[np.linspace(x,xx2,10),np.linspace(z,zz2,10)]])
@functools.lru_cache(None)
def feed_paths(name):return np.vstack([path(name,p)for p in np.arange(-20,20.01,1)])

def looks(x,z0,z1,R,W,sq):
 d={}
 for name,r in balls.items():
  # Subtract fixed cases rather than claiming perfect continuous hard contact.
  arr=feed_paths(name)
  stationary_y=r-sq
  # A spherical ball may overlap the finite rounded end of the conveyor. Axial offset 0.25,
  # lateral wander +2, field hole sag and 0.2 outer-face uncertainty all reduce the budget.
  rad_x=np.maximum(0,np.abs(arr[:,0]-x)+.25-W/2.)
  rad_z=np.maximum(z0-arr[:,1],np.maximum(0,arr[:,1]-z1))
  dist=np.sqrt((np.hypot(stationary_y+R+2.,rad_z)-R+.2)**2+rad_x**2)
  contact=r-SAG[name]-dist
  k=int(np.argmin(contact))
  d[name]=[contact[k],arr[k].tolist()]
 return d
if __name__=='__main__':
 # First inexpensive geometry gate, then actual hard mesh intersections at 2°.
 rows=[]
 for x,z0,z1,R,W,sq in itertools.product(np.arange(2.,14.01,2.),(160.,164.,168.,172.),(270.,275.,280.,285.,290.),(10.,12.75,16.),(9.,12.,16.),(5.,6.,7.)):
  y0=z0-R-2 # max fixed tip for 2mm mechanical separation even at arbitrary yaw
  if y0<142:continue
  d=looks(x,z0,z1,R,W,sq)
  worst=min(v[0]for v in d.values())
  if worst<1.5:continue
  rows.append(dict(g=(x,z0,z1,R,W,sq),min=worst,points=d,ztip=y0))
 print('passed contact',len(rows),flush=True)
 v=base(); obs=atlas(v,list(balls),list(np.arange(-20,20.01,2)),((-30.,-90.,140.),(50.,90.,315.)))
 # First gate focuses manufacturable ranges, retain explicit first end and shaft clashes.
 allr=[]
 for R in (10.,12.75,16.):
  for W in (9.,12.,16.):
   sub=[p for p in rows if p['g'][3:5]==(R,W) and p['g'][-1]<=6]
   # Only retain the shortest receiver for each lower datum / x / compression combination.
   seen=set()
   for p in sub:
    x,z0,z1,R,W,sq=p['g'];k=(x,z0,R,W,sq)
    if k in seen:continue
    seen.add(k)
    p['collisions']=[]
    for n,r in balls.items():
     for s in (-1,1):
      for tag,part,a,d in pairs_list(kit(x,r+R-sq,z0,z1,R,W,s),obs[n],2):
       p['collisions'].append([n,s,tag,part,a,d])
    allr.append(p)
  print('swept R',R,'best',[(p['g'],len(p['collisions']),p['min'])for p in sorted(allr,key=lambda o:len(o['collisions']))[:3]],flush=True)
 (Path('tracks.json')).write_text(json.dumps(allr,indent=1)+'\n')
