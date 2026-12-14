from pathlib import Path
import sys
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D.parent))
import split
from split import *
a=radians(lo);d=45.;r=22.+2.975
xb=211.-d*cos(a)-r*sin(a);zb=136.-d*sin(a)+r*cos(a)
def rear():
 C,F,M,T=pivot()
 files['tail']=np.load(D/'tail_mesh.npz')
 for s in ('L','R'):
  for n in ['Bridge','Foot','Arm']:C[s+n]=placed(s+n,('tail',s+n))
  for k in ('Post0','BHead0','Stop0','StopBolt0'):
   C[s+k]=shift(C[s+k],[xb-206.,0.,zb-112.13961141586864])
 return C,F,M,T
if __name__=='__main__':
 C,F,M,T=rear()
 for u in [lo,N,-4.,0.]:
  c=pose(C,u);v={k:q for k,q in c.items() if k[1:] in ('Post0','BHead0','Stop0','StopBolt0','Bridge','Foot','Arm')}
  print('exterior',u,coll(v,F,lambda n,k:n.endswith('Foot') and k.startswith('Inner')))
  print('internal',u,coll({k:q for k,q in v.items() if k[1:] in ('Post0','BHead0','Stop0','StopBolt0','Bridge','Arm')}, {k:q for k,q in {**c,**M}.items() if k not in v},lambda n,k:n.endswith('Bridge') and k[1:] in ('Fixed2','Stop1','Post1') or n.endswith('Arm') and k[1:].endswith('Bearing')))
 c=pose(C,-4.)
 print('tools',coll({k:v for k,v in T.items() if 'Block' not in k},{**c,**F},lambda n,k:n.startswith(k[0]+'Socket')and k.endswith('Foot')))
 P={n:c[n] for n in ['F1','F2','CaseBelt']};stay={k:v for k,v in {**c,**M,**F}.items() if k not in P}
 for k in ('RStem','RClip'):stay[k]=shift(stay[k],[0,-55,0])
 print('service-out',check(P,np.array([0.,-12.5,0.]),stay,lambda n,k:n=='F2'and k=='Motor'))
 P={k:shift(q,[0.,-12.5,0.])for k,q in P.items()}
 print('service-lift',check(P,np.array([0.,0.,132.]),stay,lambda n,k:False))
 marks={};bad=[]
 for angle in np.unique(np.r_[np.linspace(lo,0,71),-1.819881]):
  c=pose(C,angle)
  for n in ('LArm','RArm','LArm0Retain','RArm0Retain','IntakeBelt'):
   for k,v in c.items():
    if not any(k.endswith(x) for x in ('Stop0','Stop1','BHead0','BHead1','Post0','Post1','Bridge','Foot')):continue
    if np.any(np.minimum(v['B'][1],c[n]['B'][1])+4.<np.maximum(v['B'][0],c[n]['B'][0])):continue
    z=pair(c[n],v,4.)
    if z is None:continue
    if z<0. and angle not in (0.,lo):bad.append((n,k,float(angle)))
    marks[n+' '+k]=min(marks.get(n+' '+k,(1000.,0.)),(z,round(float(angle),4)))
 print(marks,bad)
