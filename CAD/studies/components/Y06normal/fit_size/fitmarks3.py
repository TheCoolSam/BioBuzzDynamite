from verify3 import *
C,F,M,tools=update()
for a in [lo,-27.,N,-12.,-7.4,0.]:
 c=pose(C,a);q={**c,**F}
 print(a,{n+'/'+k:pair(q[n],q[k],20.) for n,k in [('LArm','LStop0'),('LArm','LStop1'),('LArm','TieL3'),('LStop0','Inner_L'),('LStop1','CaseBelt'),('LStop0','FL_wheel'),('RArm','Guard_R'),('W0','Guard_R'),('W1','Guard_R'),('IntakeBelt','Guard_R')]},flush=True)
 if a==-12:
  for n,k,d in [('LArm1Bearing','LRimSpacer',1),('LPivotStay','LArm0Bearing',1),('W0','RTakeup0',-1),('W1','RTakeup1',-1),('LTakeup0','LArm0Bearing',1),('LTakeup1','LArm1Bearing',1),('LInboard','LPivotStay',1)]:
   print(n,k,'at seat / after 0.10 translation',pair(q[n],q[k],2),pair(shift(q[n],[0,.1*d,0]),q[k],2),flush=True)
