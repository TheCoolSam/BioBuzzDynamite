"""Reject continual transport contact at last active Rhino/hood opposition when possible."""
from u30 import *
def audit(x=6,z0=161.1,z1=282.5,sq=6):
 out={}
 for n,r in balls.items():
  p=[]
  for theta in np.arange(-20,20.1,1):
   q,engage=hoodset(n,theta);A=q[-1];a=48+r-1.4;b=12+r-1.4
   rel=A-[90,248];rho=np.linalg.norm(rel)
   alpha=math.atan2(rel[1],-rel[0])
   delta=math.acos(np.clip((a*a+rho*rho-b*b)/(2*a*rho),-1.,1.))
   first,last=alpha-delta,alpha+delta
   d={}
   for advance in (0.,4.,8.):
    g=last+advance/a;xp,zp=90-a*np.cos(g),248+a*np.sin(g)
    near=np.hypot(r-sq+14.25,np.maximum(0,zp-z1))-14.25
    rem=r-np.hypot(near,np.maximum(0,abs(xp-x)-4.5))
    d[advance]=[rem,float(xp),float(zp)]
   p.append([float(theta),d])
  out[n]=p
 return out
if __name__=='__main__':
 for Z in (277.5,280.,282.5,285.):
  print(Z,{n:[max(p,key=lambda s:s[1][g][0])for g in (0.,4.,8.)]for n,p in audit(z1=Z).items()})
