"""P10 transfer interlock. Was a useful roller nip, but does it release to the lift?
Scope: sphere vs wheel with nominal compliant overlap; ignores shaft, mounting, and loaded motion.
"""
from floating import *
from math import radians,cos,sin
def seated(r):return 47.5+r
def worst(L,A,r,limit):
 def z_at(angle):
  t=radians(angle);return A[0]-L*cos(t),A[1]+L*sin(t)
 upper=228.474 if r>40 else 218.06
 R=sqrt(r*r-4**2)+24
 # At each lift station, find maximal rigid separation across the allowed arm motion.
 # This intentionally grants instantaneous optimal motion, an optimistic rejection test.
 centers=[z_at(k/4)for k in range(-128,round(4*limit)+1)]
 rs=[];best=(1e9,None,None);last=seated(r)
 first=None
 for i in range(281):
  z=seated(r)+(upper-seated(r))*i/280
  q=max((hypot(x,w-z)-R,j/4-32)for j,(x,w) in enumerate(centers))
  if q[0]<-6 and first is None:first=z
  if first is None:last=z
  if q[0]<best[0]:best=(q[0],z,q[1])
 return dict(limit_deg=limit,worst_rigid_wheel_overlap_mm=-best[0],worst_Z=best[1],
             angle_at_best_clearance_for_worst_Z=best[2],last_contiguous_center_Z_with_at_most_6mm_overlap=last,first_Z_over_6mm=first)
def main():
 d=json.loads((D/'floating.json').read_text())
 out=[]
 for q in d['witnesses']:
  out.append(dict(anchor=q['anchor'],span=q['span'],normal_feed_angle=q['angle_bounds'],
                  lifts={name:[worst(q['span'],q['anchor'],r,limit)for limit in (32,55,75,90)]
                         for name,r in SIZES.items()}))
 (D/'transfer.json').write_text(json.dumps(out,indent=1)+'\n')
 print(out[0],flush=True)
if __name__=='__main__':main()
