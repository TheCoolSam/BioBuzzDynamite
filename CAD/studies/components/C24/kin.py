"""Planar game piece support test. Coordinates X,Z; angles in degrees."""
from sys import path
from pathlib import Path
path.insert(0,str(Path(__file__).resolve().parent.parent/'C23'))
from inlet import *
def mag(p):return np.linalg.norm(p,axis=-1)
def unit(p):return p/mag(p)[...,None]
def ang(p):return np.degrees(np.arctan2(p[...,1],p[...,0]))
def cs(a):return np.stack((np.cos(np.radians(a)),np.sin(np.radians(a))),axis=-1)
def perp(p):return p[...,[1,0]]*np.array([-1.,1.])
O=np.array([90.,232.])
def pp(name):
 d=P['field_ball'][name]
 base,dx,calc=work(P['working_d']);s=calc(d-4.)-dx
 phi=contact(d,s);alpha0=phi[0,0]+P['neutral']
 return d/2,alpha0,s
def wheel(name,p,engage=0):
 R,a,s=pp(name)
 b=O+(48.+R)*cs(180-a-p-engage)
 return b
def tip(b,R,H,L,r):
 rho=mag(b-H)
 a=ang(b-H)
 beta=np.degrees(np.arccos(np.clip((rho*rho+L*L-(R+r)**2)/(2*L*rho),-1,1)))
 f=H+L*cs(a-beta)
 return f
def stat(name,p,H,L,r,engage=0):
 R,a,s=pp(name)
 b=wheel(name,p,engage)
 f=tip(b,R,H,L,r)
 n=unit(b-f);v=unit(O-b)
 rho=mag(b-H)
 out=np.stack((p,b[...,0],b[...,1],f[...,0],f[...,1],ang(f-H),(v*n).sum(-1),(n*perp(v)).sum(-1),(n*perp(unit(f-H))).sum(-1),L+R+r-rho),axis=-1)
 return out
if __name__=='__main__':
 for name in ['Pollen','Nectar']:
  H=np.array([-95.,176.]);L=87;r=19
  print(name,pp(name))
  p=np.array([-22.,-20.,-15.,-10.,-5.,0.,5.,10.,15.,20.,22.])
  print('p x z tipx tipz servo into_wheel tangent drive reach')
  print(stat(name,p,H,L,r).round(3))
