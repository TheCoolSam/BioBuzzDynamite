from tail import *
C,F,M,T=rear()
mov=pose(C,0)
controls=['Motor','Block','CaseBelt','F1','F2']+[k for k in C if k[1:]in ('Foot','Arm','Bridge','Post0','StopBolt0','BHead0','Stop0','Stop1','BHead1','Post1','Hub','AnchorBearing')]
def rmin(bb):
 return np.hypot(*np.maximum(0.,np.maximum(bb[0,:2],-bb[1,:2])))
for pose_name in ['Stowed','Pollen','Nectar']:
 H={}
 for k,v in F.items():
  if v['model']!='h09':continue
  tr=np.array(v[pose_name]);q=placed(k,v['ref'],tr[:,:3],tr[:,3]);p=points(q)
  rad=np.hypot(p[:,0],p[:,1]).max();H[k]=(rad,q)
 print('upper',pose_name,sorted([(round(r,2),n)for n,(r,q)in H.items()if r>200. and q['B'][0,2]<240],reverse=True)[:12],flush=True)
 for n in controls:
  bb=C[n]['B'].copy()
  if n.endswith('Arm'):
   # B x,z arcs monotonic; rear tail x minimum taken at zero; allow complete analytic radius for tail corners.
   bb[0,:]=np.minimum(bb[0,:],mov[n]['B'][0,:]);bb[1,:]=np.maximum(bb[1,:],mov[n]['B'][1,:]);bb[0,0]=148.;bb[1,2]=190.
  mr=rmin(bb)
  candidates=[]
  for k,(rad,q) in H.items():
   if rad+3<mr or q['B'][0,2]>bb[1,2]+3 or q['B'][1,2]<bb[0,2]-3:continue
   candidates.append(k)
  if candidates:print(n,round(mr,2),candidates,flush=True)
