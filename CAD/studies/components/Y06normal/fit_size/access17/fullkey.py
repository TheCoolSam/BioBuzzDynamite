from pathlib import Path
path=Path(__file__).resolve().parent
exec((path/'insertion.py').read_text().split('for nm,L,z in')[0])
from release import windowed
C,F,M,T=windowed();c=pose(C,-4.);O={**c,**M,**F};V={k:v['B']for k,v in O.items()};get.cache_clear()
for key in ('F1','F2','W0','W1'):real(key)
insert(18.,34.5,1.75)
insert(18.,34.5,2.0)
v=O['F1'];D=np.array([36.,0.,sqrt(82.5**2-36.**2)])/82.5
target=atan2(D[2],D[0]);ctr=np.array([211.,-150.5,136.])
for axis in (np.array([0.,-1.,0.]),np.array([-sqrt(3)/2,.5,0.])):
 w=v['X'][:,:3]@axis
 phi=target-atan2(w[2],w[0]);A=np.array([[cos(phi),0.,-sin(phi)],[0.,1.,0.],[sin(phi),0.,cos(phi)]])
 O['F1']=placed('F1',v['ref'],A@v['X'][:,:3],ctr+A@(v['X'][:,3]-ctr));get.cache_clear()
 print('screw toward opposite pulley angle',round(degrees(phi)%360,4),'outside R9.65 bit clearance obstacle',collision('none',ctr+9.65*D,ctr+26.*D,1.75)or 'none')
