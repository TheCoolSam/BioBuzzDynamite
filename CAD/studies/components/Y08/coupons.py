"""Passive fit-only coupons for the specific direct encoder and support bearings; not running parts.
One/two/three top dimples identify the candidate. Measure as printed. No interference fit intended."""
from proto import *
from math import acos,degrees
def dots(o,n,r,z,h):
 q=o.cut(*[vc(r*cos(rad(28*i)),r*sin(rad(28*i)),z-.5,.7,h+.5) for i in range(n)])
 assert q.is_valid and len(q.solids())==1
 return q.solids()[0]
def testset():
 for n,af in enumerate((12.52,12.58,12.64),1):
  lash=2*(30.-degrees(acos(12.7*sqrt(3)/(2*af))))*32/140
  h=vc(0,0,0,11,2.4).fuse(hexp(af,2.35,15.05,30.3048))
  yield ('AF%04d_%ddot'%(round(100*af),n),dots(h,n,9,2.4,.1),'predicted hex-only reversal play %.3f degrees of yaw'%lash)
 for n,j in enumerate((16.88,16.92,16.96),1):
  q=vc(0,0,0,12.,2.4).fuse(vc(0,0,2.35,j/2,8.15))
  yield ('LAND%04d_%ddot'%(round(100*j),n),dots(q,n,10.,2.4,.1),'test with support bearing, do not press')
 for n,j in enumerate((23.04,23.08,23.12),1):
  q=vc(0,0,0,14.25,7.).cut(hole(0,0,10.30),vc(0,0,1.8,j/2,6.0))
  yield ('SEAT%04d_%ddot'%(round(100*j),n),dots(q,n,12.9,7.,.1),'test bearing outer ring seat')
if __name__=='__main__':
 for name,v,description in testset():
  print(name,round(v.volume,3),description)
  if '--coupon-step' in sys.argv:b.export_step(v,name+'.step')
