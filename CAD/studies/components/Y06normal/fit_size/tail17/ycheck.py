from tail import *
C,F,M,T=rear()
def proxy(q):
 v=points(q);f=triangles(q['ref']).astype('int32');s=fcl.BVHModel();s.beginModel(len(f),len(v));s.addSubModel(v,f);s.endModel();return fcl.CollisionObject(s)
w=proxy(C['RFoot'])
for n in ['Tilt_lead','PAxon','PFrame','PFrame_bolt_3']:
 v=F[n];tr=np.array(v['Pollen']);q=placed(n,v['ref'],tr[:,:3],tr[:,3]);z=proxy(q);V=points(q);r=np.hypot(V[:,0],V[:,1]).max()
 same=all(np.allclose(np.array(v[pose]),tr,atol=1e-6) for pose in ['Stowed','Nectar'])
 values=[]
 for u in np.arange(-145.,145.01,.25):
  a=radians(u);z.setTransform(fcl.Transform(np.array([[cos(a),-sin(a),0.],[sin(a),cos(a),0.],[0.,0.,1.]]),np.zeros(3)))
  if fcl.collide(w,z,fcl.CollisionRequest(),fcl.CollisionResult()):values.append((-1.,u))
  else:values.append((fcl.distance(w,z,fcl.DistanceRequest(),fcl.DistanceResult()),u))
 print(n,'same',same,'min',min(values),'bound',round(float(min(values)[0]-2*r*sin(radians(.125/2))),4),'interference',sum(p[0]<0 for p in values),flush=True)
