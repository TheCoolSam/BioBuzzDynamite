from verify3 import *
C,F,M,T=update()
def mirror(v,s=-1):
 a=v.copy();a['X']=v['X'].copy();R=np.diag([s,s,1]);a['X'][:,:3]=R@a['X'][:,:3];a['X'][:,3]=R@(a['X'][:,3]-[231,0,136.+sqrt(82.5**2-20**2)])+[211,0,136.]
 V=points(a);a['B']=np.array([V.min(0),V.max(0)]);return a
p={k:mirror(v)for k,v in C.items() if k.startswith(('Block','Motor'))}
f={**F,**M,**{k:v for k,v in C.items()if k in ('RStop0','RStop1','RStopBolt0','RStopBolt1','RPivotStay','RArm0Bearing','RArm')}}
for n,v in p.items():
 print(n,v['B'].round(3).tolist())
 for k,w in f.items():
  if np.any(np.minimum(w['B'][1],v['B'][1])+4.<np.maximum(w['B'][0],v['B'][0])):continue
  d=pair(w,v,4.)
  if d is not None and d<4.:print(' near: ',n,k,round(d,5))
v=points(p['Motor']);r=np.hypot(v[:,0]-211,v[:,2]-136)
for lim in [3.6,4.1,5.,6.,7.,8.,9.,10.]:print('nearest hard shoulder >',lim,(-v[r>lim,1]).max())
print('possible radial neighbors in nominal upper mesh (not a yaw check):')
for k,w in F.items():
 if w['model'] not in ('h09','y06')or w['B'][0,2]>159.:continue
 if np.linalg.norm(np.max(abs(w['B'][:,:2]),axis=0))<186.:continue
 V=points(w);V=V[V[:,2]<=159.]
 if len(V): print(k,round(np.hypot(V[:,0],V[:,1]).max(),2))
