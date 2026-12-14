from split import *
C,F,M,tools=pivot();c=pose(C,-4.);A={**c,**F,**M};P={n:c[n] for n in ['F1','F2','CaseBelt']};stay={k:v for k,v in A.items() if k not in P}
# The coaxial shaft is slid outward through the REX bores of the held arm pulley and the collar.
q=stay['RStem'];stay['RStem']=shift(q,[0,-55,0]);stay['RClip']=shift(stay['RClip'],[0,-55,0])
# Motor shaft and keyed REX interfaces are deliberately held coaxial, not checked for a forced misclock.
print('slot',stay['RStem']['B'][1,1],stay['RFixed2']['B'][1,1],flush=True)
print('out',check(P,np.array([0.,-12.5,0.]),stay,lambda n,k:n=='F2'and k=='Motor'),flush=True)
P={k:shift(q,[0.,-12.5,0.])for k,q in P.items()}
print('rise',check(P,np.array([0.,0.,132.]),stay,lambda n,k:False),flush=True)
print('right swing retained',check({k:c[k] for k in ['W0','W1','IntakeBelt']},np.array([0.,-25.,0.]),A,lambda n,k:k in ('IntakeAxle','RStem','RClip','W0','W1','IntakeBelt')),flush=True)
print('side tools',coll({k:v for k,v in tools.items()if 'Block'not in k},{**F,**c},lambda n,k:n.startswith(k[0]+'Socket') and k.endswith('Foot')),flush=True)
for deg in [lo,N,-4.,-1.,0.]:
 cc=pose(C,deg)
 print('outside',round(deg,4),coll(cc,F,lambda n,k:n.endswith('Foot')and k.startswith('Inner')),flush=True)
stops={k:v for k,v in c.items() if any(q in k for q in ['Stop','Post','Bridge','BHead'])}
qs={};bad=[]
for angle in np.linspace(lo,0,71):
 cc=pose(C,angle)
 for n in ['RArm','RArm0Retain','RArm1Retain','IntakeBelt','SwingLock1','W1','IntakeAxle','LArm0Retain','LArm1Retain','LArm']:
  for k,v in stops.items():
   if np.any(np.minimum(v['B'][1],cc[n]['B'][1])+3.<np.maximum(v['B'][0],cc[n]['B'][0])):continue
   d=pair(cc[n],v,3.)
   if d is None:continue
   if d<0 and angle not in (0.,lo):bad.append((angle,n,k))
   qs[n+' '+k]=min(qs.get(n+' '+k,(4000,0)),(d,round(float(angle),5)))
print('stops',qs,flush=True);print('bad',bad,flush=True)
