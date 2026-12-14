from rig import *
import build123d as b
from pathlib import Path
D=Path(__file__).parent
R=24.; sx=7.; sz=219.; gap=66.
t=np.array([.75,0.,.66]);t/=np.linalg.norm(t);a=np.array([-t[2],0.,t[0]])
items=[]
def c(point,rad,w):return b.Plane(origin=tuple(point),z_dir=tuple(a)).location*b.Cylinder(rad,w)
for s in [-1,1]:
 p=np.array([sx,s*(33+R),sz])
 items.extend([c(p,R,16.),c(p+17*a,4.65,26.),c(p+31*a,7.5,5.)])
# Separation keeps a conditional receiver from being mistaken for a passive part of the fixed lift.
C=b.Compound(children=items)
b.export_brep(C,str(D/'Conditional-yaw-receiver-HOLD.brep'))
b.export_step(C,str(D/'Conditional-yaw-receiver-HOLD.step'))
print('Normal +X/+Z feed',t,'unloaded gap',gap,'Pollen/Nectar nominal overlap each tire',(71.12-gap)/2,(91.948-gap)/2)
