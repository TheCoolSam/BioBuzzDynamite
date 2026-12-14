from verify3 import *
base=Path(__file__).resolve().parent
def placed(name,key,rot=np.eye(3),ofs=(0.,0.,0.)):
 v={'name':name,'model':'bridge','ref':key,'X':np.hstack([np.asarray(rot),np.array(ofs).reshape((3,1))])}
 V=points(v);v['B']=np.array([V.min(0),V.max(0)]);return v
def pivot():
 C,F,M,tools=update()
 for g in ['stock','bridge_stock']:files[g]=np.load(base/(g+'.npz'))
 C.pop('PivotAxle');C.pop('CaseBelt')
 for n in 'LR':
  for k in ('Retain','Bolt-1','Bolt1'):C.pop(n+'Anchor'+k)
 for n in list(C):
  if n.startswith(('Motor','Block'))or n in ('F1','F2'):
   q=C[n];rot=np.diag([-1.,-1.,1.]);c0=np.array([231.,0.,136.+sqrt(82.5**2-20.**2)]) if n!='F1'else np.array([211.,0.,136.]);dest=np.array([247.,0.,136.+sqrt(82.5**2-36.**2)]) if n!='F1'else c0
   C[n]=placed(n,q['ref'],rot@q['X'][:,:3],rot@(q['X'][:,3]-c0)+dest)
 for n in ('RFoot','LFoot','RBridge','LBridge','RBShim','LBShim'):C[n]=placed(n,('bridge_stock',n))
 C['CaseBelt']=placed('CaseBelt',('stock','run'))
 low=136.-5*tan(radians(lo))-(19.5+2.975)/cos(radians(lo));high=160.975
 for k,s in [('R',-1),('L',1)]:
  for j,(x,z) in enumerate([(206.,low),(250.,high)]):
   mat=np.diag([1.,s,s])
   C[k+'Post'+str(j)]=placed(k+'Post'+str(j),('bridge_stock','post'),mat,(x,132.*s,z))
   C[k+'Stop'+str(j)]=placed(k+'Stop'+str(j),('bridge_stock','1502'),mat,(x,187.43*s,z))
   hb=np.array([[1.,0.,0.],[0.,0.,-s],[0.,s,0.]])
   C[k+'BHead'+str(j)]=placed(k+'BHead'+str(j),('bridge_stock','2800'),hb,(x,164.43*s,z))
   C[k+'StopBolt'+str(j)]=shift(F['Tie'+k+'3_I'],[x-186.,s*(-3.43),z-96.])
  C[k+'Fixed2']=shift(C[k+'AnchorBearing'],[0.,s*43.43,0.])
  q=C[('L' if k=='R'else 'R')+'Arm0Bearing']
  C[k+'AnchorBearing']=shift(q,[0.,s*(198.+127.),0.])
  C[k+'Hub']=shift(C[k+'Hub'],[0.,-s*1.,0.])
  shiftS=np.array([-41.41131588,37.75074869,13.18951651])
  R=np.array([[0.,0.,-1.],[0.,1.,0.],[1.,0.,0.]])
  if k=='L':R=np.diag([1.,1.,1.])@R
  R=np.array([[cos(radians(30)),0.,sin(radians(30))],[0.,1.,0.],[-sin(radians(30)),0.,cos(radians(30))]])@R
  p=np.array([211.,-167.5 if k=='R'else 160.5,136.])-R@shiftS
  C[k+'Stem']=placed(k+'Stem',('stock','S1040_0'),R,p)
  C[k+'Clip']=placed(k+'Clip',('stock','S1040_1'),R,p)
 return C,F,M,tools
if __name__=='__main__':
 C,F,M,T=pivot();Q={**C,**M,**F}
 for k in ('RAnchorBearing','LAnchorBearing','RFix"+"ed2','RHub','RStem','RClip','LStem','LClip','RPost0','RBHead0','RStop0'):
  k=k.replace('"+"','');print(k,Q[k]['B'].round(3).tolist(),flush=True)
 for n in ['RBridge','LBridge','RFoot','LFoot','CaseBelt','RPost0','RPost1','RStop0','RStop1','RBHead0','RBHead1','RFixed2','F1','F2']:
  hits=[];near=[]
  for k,v in Q.items():
   if k==n or k.startswith(('Gecko','RVector','LVector')):continue
   if np.any(np.minimum(v['B'][1],Q[n]['B'][1])+2.<np.maximum(v['B'][0],Q[n]['B'][0])):continue
   d=pair(Q[n],v,2.)
   if d is None:continue
   if d<0:hits.append(k)
   elif d<=2:near.append((k,d))
  print(n,hits,near,flush=True)
