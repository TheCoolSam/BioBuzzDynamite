"""Candidate physical stationary yaw handoff utilizing standard 120-5M-09 instead of hypothetical ~76-mm loop.
8T or 16T stock-like pulleys, parametric timing pitch and actual cross-section bounds. No release.
"""
from direct33 import *
from pathlib import Path
from scipy.optimize import brentq
U=Path(__file__).parent
v=updated(base())
sz={8:dict(p=8*5/(2*math.pi),fl=7.546197823679171,rad=8.05),16:dict(p=16*5/(2*math.pi),fl=13.979068968427004,rad=14.415)}
def geom(Ntop,Nlow,L):
 P=sz[Ntop];Q=sz[Nlow];a=P['p'];b=Q['p'];dr=b-a
 # Centers shifted sideways by dr so the ball-facing pitch tangent remains vertical.
 # d is center-center; stock belt phase length solved on the theoretical pitch line.
 def belt(d):
  beta=math.asin(dr/d)
  return 2*math.sqrt(d*d-dr*dr)+math.pi*(a+b)+2*dr*beta
 x=brentq(lambda x:belt(x)-L,max(abs(dr)+.0001,max(P['fl'],Q['fl'])/2),250)
 dz=math.sqrt(x*x-dr*dr)
 return dz,dr
def features(r,tx,bx,L,sq):
 P=sz[tx];Q=sz[bx];h,dy=geom(tx,bx,L)
 za=149.-P['rad'];zb=za-h
 # 6.5 squeeze on the playing piece at its matched setting, unobstructed side rails.
 yc=r-sq+P['rad'];yb=yc+dy
 f={}
 for s in (-1,1):
  a=np.array([1.,0,0])
  f.update({
   f'{s} top flange':cyl([0,s*yc,za],a,P['fl'],12.),
   f'{s} low flange':cyl([0,s*yb,zb],a,Q['fl'],12.),
   f'{s} top belt-wrap':cyl([0,s*yc,za],a,P['rad'],9.),
   f'{s} low belt-wrap':cyl([0,s*yb,zb],a,Q['rad'],9.),
   f'{s} ball-face belt':box([0,s*(r-sq+1.2),(za+zb)/2.],[9.,2.4,za-zb]),
   f'{s} top shaft':cyl([0,s*yc,za],a,3.2,23.),
   f'{s} low shaft':cyl([0,s*yb,zb],a,4.66 if bx==16 else 3.2,24.),
  })
  q0=np.array([0,s*(yc+P['rad']-1.1),za]);q1=np.array([0,s*(yb+Q['rad']-1.1),zb])
  q=q0-q1;C=(q0+q1)/2;l=np.linalg.norm(q);t=q/l;k=np.cross(t,a)
  W=np.column_stack((a,k,t));dims=np.array([9.,2.4,l]);bb=(abs(W)@dims)/2
  f[f'{s} outside belt-return']=(fcl.CollisionObject(fcl.Box(*dims),fcl.Transform(W,C)),np.array([C-bb,C+bb]))
 return f,(za,zb,yc,yb)
if __name__=="__main__":
 out={}
 for tag,r in RADII.items():
  d=scene(v,tag)
  q=atlas({n:g for n,g in d.items()if n.startswith(('K/','Y/','P/'))and g['unit']!='tower'},[-19,-77,65],[19,77,157])
  for tx,bx,L in ((8,8,120.),(8,16,120.),(16,8,120.),(16,16,120.),(16,16,150.),(8,8,180.)):
   f,num=features(r,tx,bx,L,6.5)
   judged={k:score(o,q)for k,o in f.items()}
   failed={k:d for k,d in judged.items()if d[0]<2}
   z=np.arange(145.,177.,.025);R=sz[tx]['rad'];end=num[0]
   m=r-.5+R-np.hypot(r-6.5+1.5+R,np.maximum(0,z-end))
   ii=np.where(m>=1.5)[0]
   facts=dict(hw=dict(top_teeth=tx,bottom_teeth=bx,pitch_length=L),center_Z_top_bottom=num[:2],y_centers=num[2:],hard=failed,minimum=min(judged.values()),last_center_above_Z=z[ii[-1]] if len(ii)else None)
   out[f'{tag}/{tx}/{bx}/{L}']=facts; print(tag,facts,flush=True)
 (U/'fixed46.json').write_text(json.dumps(out,indent=2))
