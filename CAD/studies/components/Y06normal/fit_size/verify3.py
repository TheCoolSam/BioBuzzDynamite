from test3 import *
import test3 as t
from functools import lru_cache
from math import *
lo=degrees(asin(-46.88/82.5));hi=0.;N=degrees(asin((109.948-136.)/82.5))
orig=t.init
def update():
 orig('Pollen')
 c=t.C
 for n in ('W0','W1','IntakeBelt'):c[n]=shift(c[n],[0.,-2.5,0.])
 for n in ('SwingLock0','SwingLock1'):c[n]=shift(c[n],[0.,1.,0.])
 for n in ('PivotAxle','IntakeAxle'):c[n]=shift(c[n],[0.,-3.50,0.])
 for k,s in [('L',1.),('R',-1.)]:
  for part in ('Takeup1','Gap'):
   n=k+part;c[n]=shift(c[n],[278.88604864035,0.,89.12])
  for i,(x,z) in enumerate([(206.,110.90345846654228),(244.,161.5)]):
   for suffix,name in [('',k+'Stop'+str(i)),('_I',k+'StopBolt'+str(i))]:
    c[name]=shift(t.F['Tie'+k+'3'+suffix],[x-186.,s*(-3.43),z-96.])
 return c,t.F,t.M,t.tools
def pose(C,angle):
 c={k:v.copy() for k,v in C.items()}
 theta=radians(angle-lo)
 R=np.array([[cos(theta),0.,-sin(theta)],[0.,1.,0.],[sin(theta),0.,cos(theta)]])
 axis=np.array([211.,0.,136.]);tor=np.array([211.+82.5*cos(radians(angle))-278.88604864035,0.,136.+82.5*sin(radians(angle))-89.12])
 for n,v in list(c.items()):
  if n.endswith('Arm')or n=='IntakeBelt'or ('Arm'in n and 'Retain'in n):
   A=v['X'].copy();A[:,:3]=R@A[:,:3];A[:,3]=R@(A[:,3]-axis)+axis
   v['X']=A;V=points(v);v['B']=np.array([V.min(0),V.max(0)])
  elif n in ('W1','IntakeAxle','SwingLock1','LTakeup1','RTakeup1','LGap','RGap') or n.startswith(('LVector','RVector','Gecko','LGeckoGap','RGeckoGap','LWingGap','RWingGap','LArm1Bearing','RArm1Bearing','LRimSpacer','RRimSpacer')):c[n]=shift(v,tor)
 return c
def check(path,inc,stay,exclude):
 measured=[];hits=[]
 for n,v in path.items():
  for n2,q in stay.items():
   if n==n2 or exclude(n,n2):continue
   A=v['B'];B=q['B'];swept=A+np.array([np.minimum(np.zeros(3),inc),np.maximum(np.zeros(3),inc)])
   broad=np.linalg.norm(np.maximum(0.,np.maximum(swept[0]-B[1],B[0]-swept[1])))
   if broad>4.:continue
   if broad>0.005:measured.append((round(float(broad),4),n,n2,'aabb'));continue
   if 'Vector'in n or 'Vector'in n2:hits.append((n,n2,'broad'));continue
   vmin=8.;where=0.
   for dd in np.linspace(0.,1.,int(np.linalg.norm(inc)*2)+1):
    a=shift(v,dd*inc)
    if np.any(np.minimum(a['B'][1],B[1])+4.<np.maximum(a['B'][0],B[0])):continue
    d=pair(a,q,4.)
    if d is not None and d<vmin: vmin=d;where=dd
    if vmin<0.:break
   if vmin<0.:hits.append((n,n2,round(where,3)))
   elif vmin<4.:measured.append((round(float(vmin),4),n,n2,'fcl'))
 return hits,sorted(measured)[:6]
def screen():
 C,F,M,tools=update()
 for angle in [lo,N,-12.,-7.4,0.]:
  c=pose(C,angle)
  blocks=coll(c,F,lambda n,k:n.endswith('Foot') and k.startswith('Inner'))
  stop={n:v for n,v in c.items() if 'Stop'in n}
  contact=coll(stop,{n:v for n,v in c.items() if 'Stop' not in n and 'Foot' not in n})
  toolsblocked=coll(tools,{**F,**c},lambda n,k:(n.startswith(k[0]+'Socket')and k.endswith('Foot'))or ('BlockBit'in n and k.startswith(('Block','LFoot'))))
  print('angle',round(angle,3),'outside',blocks,'stops vs other',contact,'tools',toolsblocked[:4],flush=True)
 c=pose(C,0.)
 entry={}
 for n,v in c.items():
  if n in ('LFoot','RFoot','F2','F1','Motor','CaseBelt')or n.startswith(('LAnchor','RAnchor','Block','LStop','RStop')):
   direction=1. if n.startswith('R') else -1.
   entry[n]=shift(v,np.array([0.,direction*.60,0.]))
  else:entry[n]=v
 print('drop',check(entry,np.array([0.,0.,100.]),F,lambda n,k:False),flush=True)
 active={**c,**F,**M}
 for label,names,move in [('Right',{'W1','W0','IntakeBelt'},-25.),('LeftCollars',{'SwingLock0','SwingLock1','LTakeup0','LTakeup1'},24.),('LeftArm',{n for n in c if n.startswith('LArm')},35.),('LeftPivotStop',{'LPivotStay','LInboard'},45.),('Left',{'F1','F2','CaseBelt'},82.)]:
  path={k:active.pop(k)for k in names}
  stay={n:v for n,v in active.items()if n not in ('IntakeAxle','PivotAxle') and not(label=='Left'and n=='Motor')}
  print(label,check(path,np.array([0.,move,0.]),stay,lambda n,k:False),flush=True)
if __name__=='__main__':screen()
