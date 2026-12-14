"""Recoverable local R86 + R93 and R66 reference poses. All dimensions mm from the original R82 table, R86/R93 sources and R57.
No imports from external /tmp branch folders. This module contains the original equations used to construct those parts.
"""
import build123d as b
import numpy as np
from functools import lru_cache
def vec(a):
 t=np.radians(a);return np.array([-np.cos(t),np.sin(t)]).T
O=np.array([90.,248.])
def xzp(poly,y,w):
 chain=b.Wire.make_polygon([(x,y,z)for x,z in poly],close=True)
 return b.Solid.extrude(b.Face(chain),(0,w,0))
def arc_strip(angA,angB,r0,r1,y,w):
 a=np.arange(angA,angB+.001,.25)
 c=vec(a);p=np.vstack((O+r0*c,(O+r1*c)[::-1]))
 return xzp(p,y,w)
def beam(p,t,sx,sy):
 p=np.array(p);t=np.array(t);a=t-p;l=np.linalg.norm(a);a/=l
 x=np.cross([0.,1.,0.],a);x/=np.linalg.norm(x)
 return b.Plane(origin=tuple((p+t)/2),z_dir=tuple(a),x_dir=tuple(x)).location*b.Box(sx,sy,l+2.)
@lru_cache(None)
def original86():
 xb,zb=-61.,289.;pieces=[]
 for y,rad,off in [(22.,105.,9.5),(-10.,129.,13.5)]:
  guide=arc_strip(-18,25,rad,rad+3.,y,off+1.)
  cleat=arc_strip(15.25,20.75,rad+2.2,rad+11.,y+off-.5,4.)
  x,z=O+(rad+9.5)*vec(18.)
  join=beam([x,y+off+1.,z],[xb,y+off+1.,zb],6.,3.43)
  pieces.append(guide+cleat+join)
 y0,y1=4.5,32.5
 bar=b.Pos(xb,(y0+y1)/2,zb)*b.Box(6.,y1-y0+7.,7.)
 G=bar+pieces[0]+pieces[1];assert G.is_valid and len(G.solids())==1
 return G
def original93():
 def bx(x,y,z,a,c,d):return b.Pos(x,y,z)*b.Box(a,c,d)
 x,y,z=-61.,32.,301.
 base0=bx(x,y,z-6.475,30.,12.,4.65)
 cheeks=bx(x,y,z,16.,12.,8.3)-bx(x,y,z+.15,8.30,14.,8.30)
 base=base0+cheeks;cap=bx(x,y,z+5.65,30.,12.,3.)
 for xx in [x-10.5,x+10.5]:
  base-=b.Pos(xx,y,z-5.)*b.Cylinder(2.2,15.)
  cap-=b.Pos(xx,y,z+5.)*b.Cylinder(2.2,10.)
 return original86()+bx(x,y,z-7.6,6.,12.,4.)+base,cap
def alter(X,Z,r,theta,phi,sz,sq):
 t=np.array([-np.cos(np.deg2rad(theta)),0.,np.sin(np.deg2rad(theta))])
 w=np.array([np.sin(np.deg2rad(theta)),0.,np.cos(np.deg2rad(theta))])
 n=w*np.cos(np.deg2rad(phi))+np.array([0.,1.,0.])*np.sin(np.deg2rad(phi))
 m=np.cross(t,n)
 return {s:{'at':np.array([X,0.,Z])+s*(r+sz-sq)*n,'axis':m*s}for s in [-1,1]}
if __name__=='__main__':
 from pathlib import Path
 from cadbank import box,report
 root=Path(__file__).resolve().parent
 q=b.import_brep(str(root/'base93/R93-Pollen-Saddle-HOLD.brep')).solids()[:2]
 test={}
 for n,a,c in zip(['Saddle','Keeper'],original93(),q):
  test[n]=dict(mm3=a.volume,delta_mm3=abs(a.volume-c.volume),bbox_delta_mm=float(abs(box(c)-box(a)).max()),solids=len(a.solids()),valid=bool(a.is_valid))
  assert test[n]['delta_mm3']<1e-5 and test[n]['bbox_delta_mm']<1e-6 and test[n]['valid'] and test[n]['solids']==1
 print('R93 native reconstruction',test);report(root/'origin99.json',test)
