from mini import *
def relocate(f,st,px,ph,L):
 d=71.12 if st=='Pollen'else 91.948
 z=d+18; P=np.array([px,0.,ph]);old=np.array([274.,0.,136.])
 lat=sqrt(L*L-(z-ph)**2)
 W=np.array([px+lat,0.,z]);W0=np.array([274+sqrt(82.5**2-(z-136)**2),0.,z])
 q={}
 for n,v in f.items():
  if v['model']!='p12':continue
  z0=v['unit']
  if z0 not in ('pivot','inlet') and n not in ('W0','W1','IntakeBelt'):continue
  if (n.endswith('Arm') or n=='IntakeBelt') and L!=82.5:continue
  if n in ('W0','SwingLock0','PivotAxle') or 'Arm0'in n or 'PivotStay'in n or n.endswith('Arm')or n=='IntakeBelt':s=P-old
  else:s=W-W0
  q[n]=shift(v,s)
 print('case',st,px,ph,L,'x',round(W[0],3),'length',round(W[0]+170,3),'gap',round(hypot(W[0]-212,z-48.15)-48.147-24,3),'reserve',round(457.2-W[0]-170,3),flush=True)
 targets={n:v for n,v in f.items()if n not in q and (v['model']!='p12' or n in ('LPlate','RPlate','Motor','Block','F2','FrontBelt','Lane11Tread','Lane10Tread','LPair2Lock','RPair2Lock','Lane11Axle','Lane10Axle','Lane01Tread','Lane00Tread','Lane00Axle','LTruss0','RTruss0'))}
 hits=[]
 for n,v in q.items():
  if 'Vector'in n:continue
  for n1,b in targets.items():
   if np.any(np.minimum(v['B'][1],b['B'][1])<np.maximum(v['B'][0],b['B'][0])):continue
   if pair(v,b)==-1.:hits.append([n,n1])
 print('  moving hits',hits[:60],flush=True)
 for n1 in ('FL_wheel','FR_wheel','Inner_L','Guard_L','LPlate','Block','Motor'):
  A=targets[n1]['B']
  for n in ('LVector0','LVector1','LVector2','LVector3','LVector4','RVector0','RVector1','RVector2','RVector3','RVector4'):
   B=q[n]['B']
   if np.any(np.minimum(A[1],B[1])<np.maximum(A[0],B[0])):continue
   # Cylinder enclosure spin; no need for huge vendor triangulation.
   if n1.endswith('wheel'):continue
   print('  vector vs box',n1,n,'d',round(np.linalg.norm(np.maximum(0,np.maximum(A[0]-W,W-A[1]))[[0,2]])-24,3))
 return q
if __name__=='__main__':
 for st in ('Pollen','Nectar'):
  f=load(st)
  for g in [(206.,136.,82.5),(209.,136.,82.5),(213.,106.,64),(212.,106.,65)]:relocate(f,st,*g)
