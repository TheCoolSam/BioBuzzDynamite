from verify3 import *
from scipy.optimize import minimize_scalar
C,F,M,tools=update()
def moved(v,ax):
 a=v.copy();a['X']=v['X'].copy();R=np.diag([-1.,-1.,1.]);a['X'][:,:3]=R@a['X'][:,:3];a['X'][:,3]=R@(a['X'][:,3]-[231,0,136.+sqrt(82.5**2-20**2)])+ax
 V=points(a);a['B']=np.array([V.min(0),V.max(0)]);return a
def proxy(q):
 # Thin-triangle broad phase; assemble BVH once, using actual triangles.
 v=points(q);f=triangles(q['ref']).astype('int32');s=fcl.BVHModel();s.beginModel(len(f),len(v));s.addSubModel(v,f);s.endModel()
 return fcl.CollisionObject(s)
def grid(q,labels):
 I=proxy(q)
 for k in labels:
  v=F[k];b=v['B'];rad=np.linalg.norm(np.max(abs(b[:,:2]),axis=0))
  V=points(v);V=V[V[:,2]<=q['B'][1,2]+4.]
  if len(V)==0:continue
  R=np.hypot(V[:,0],V[:,1]).max()
  w=proxy(v);ds=[]
  def test(u):
   a=radians(u);Q=np.array([[cos(a),-sin(a),0.],[sin(a),cos(a),0.],[0.,0.,1.]])
   w.setTransform(fcl.Transform(Q,np.zeros(3)))
   return fcl.distance(I,w,fcl.DistanceRequest(),fcl.DistanceResult())
  for u in np.arange(-145.,145.1,1.):ds.append((test(u),u))
  d,u=min(ds)
  opt=minimize_scalar(test,bounds=(max(u-1,-145),min(u+1,145)),method='bounded')
  print(k,'min(gap,yaw)',float(opt.fun),float(opt.x),'hits',sum(d<0 for d,u in ds),flush=True)
print('coaxial drive')
grid(moved(C['Motor'],[211.,0.,136.]),['MotorMount','Spine','YawBase'])
print('P17-mirrored motor')
q=moved(C['Motor'],[231.,0.,136.+sqrt(82.5**2-20**2)])
labels=[]
for k,v in F.items():
 if v['model']!='h09':continue
 b=v['B']
 if b[0,2]>237 or b[1,2]<195 or np.linalg.norm(np.max(abs(b[:,:2]),axis=0))<206.:continue
 labels.append(k)
print(labels);grid(q,labels)
