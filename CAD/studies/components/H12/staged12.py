"""Isolation bound for a HELD FTC sphere; a position check, never a feeder or yaw support model."""
from mechanical12 import *
def guard():
 # map (0, +/-5, 165) through inverse pitch. Both x and -v monotonic on [5.5,45.5] deg.
 a,b=np.radians([5.5,45.5]);assert b<math.atan2(90.,83.)
 xi=lambda q:-90*math.cos(q)+83*math.sin(q)
 zi=lambda q:-90*math.sin(q)-83*math.cos(q)
 A=np.array([[xi(a),-5.,zi(b)],[xi(b),5.,zi(a)]])
 clearance=[];service=[];sleeve=[]
 for k,q in P.items():
  u=q['unit']
  if u not in ('fixed','slide','arm','follower'):continue
  pts=mesh(k,np.linalg.inv(m0)@neutral[k]);B=bb(pts)
  if u in ('slide','follower'):B[0,0]-=37.5
  if u=='follower':B[1,2]+=9.1
  if u=='arm':
   rad=np.linalg.norm((pts-center)[:,[0,2]],axis=1).max()
   B[:,[0,2]]=center[[0,2]]+np.array([[-rad],[rad]])
  # All actual sleeves lie inside radius-12 cylinders. Use their axis independently from box bound.
  raw=near(A,B)-45.974;lim=raw
  if k.startswith('Sleeve_'):
   uv=bb(pts)[:,[0,2]].mean(0);maxr=np.linalg.norm(pts[:,[0,2]]-uv,axis=1).max()
   assert maxr<12.03
   C=np.array([uv-[37.5,0],uv]);assert u=='slide'
   lim=max(raw,near(A[:,[0,2]],C)-max(maxr,12.)-45.974)
   sleeve.append([k,uv.tolist(),maxr,lim])
  clearance.append([lim,k,raw])
  service.append([raw,k])
 return dict(test='Nominal moving hood only. No feeder geometry, no feed proof.',pitch=[-20,20],slide=[0,37.5],stage_world=[0,'+/- 5',165],local_bounds=A.tolist(),count=len(clearance),closest=sorted(clearance)[:8],raw_boxes=sorted(service)[:6],sleeve=sleeve)
if __name__=='__main__':
 r=guard(); print(r);Path('stage12.json').write_text(json.dumps(r,indent=1))
