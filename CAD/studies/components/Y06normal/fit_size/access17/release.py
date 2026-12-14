"""J211-C service candidate. Inherit the P17 rear-tab candidate, swapping only the motor-side support + 1 mm stop sleeves."""
from pathlib import Path
import sys
here=Path(__file__).resolve().parent;sys.path.insert(0,str(here.parent/'tail17'))
from tail import *
def windowed():
 C,F,M,T=rear()
 files['slotB']=np.load(here/'slotB.npz')
 C['RFoot']=placed('RFoot',('slotB','RFoot'))
 for k,s in [('R',-1.),('L',1.)]:
  C[k+'HubShim']=shift(C[k+'Inboard'],[0.,-66.*s,0.])
 return C,F,M,T
if __name__=='__main__':
 C,F,M,T=windowed()
 print('ligaments mm from R4 rounded rectangular slot in plate; X=211+28.5*36/82.5, Z=136+28.5*sqrt(1-(36/82.5)^2)')
 u=36/82.5;w=sqrt(1-u**2)
 for x,z,r in [(211.,136.,7.05),(250.,160.975,2.2),(xb,zb,2.2),(247.,136.+82.5*w,19.45)]:
  dx=x-211.;dz=z-136.
  l=dx*u+dz*w-28.5;t=-dx*w+dz*u
  print(x,z,'neck',round(hypot(max(abs(l)-5.,0.),max(abs(t)-16.,0.))-4.-r,5))
 v=files['slotB']['vRFoot']; print('plate',v.min(0),v.max(0))
 for k in 'RL':
  print(k,C[k+'HubShim']['B'])
  print('seat check',k,coll({k+'HubShim':C[k+'HubShim']},C,lambda n,q:q in (k+'AnchorBearing',k+'Hub',k+'Stem')))
 p=pose(C,-4.)
 for j in ['RHub','RPivotStay','F1','W0']:
  print(j,C[j]['B'].round(2))
