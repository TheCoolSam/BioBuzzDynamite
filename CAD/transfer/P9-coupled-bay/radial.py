"""Resolve side seat box false positives against the round stock yaw parts."""
from outboard import *
def main():
 v=updated(base());data={}
 for label,m,p,yaw in LABELS:
  scene0=scene(v,m,pitch=p,yaw=yaw)
  for n in ('Y/YawGear','Y/RingOuter'):
   g=scene0[n];vv,_=verts(g['key']);r=max(np.linalg.norm(points(vv,g['T'])[:,:2],axis=1))
   data.setdefault(n,[]).append([label,float(r)])
 mins={str(c):hypot(max(abs(c)-4,0),132) for c in (-24,40)}
 out=dict(mesh_radial_mm=data,minimum_beam_radial_mm=mins,mesh_radial_allowance_mm=.2,
          minimum_gap_mm=min(mins.values())-max(row[1]for rows in data.values()for row in rows)-.2,
          scope='Mesh vertex cap plus 0.20 mm modeled tessellation reserve, not seat beam anchoring. Only round parts previously flagged by AABB.')
 report(D/'radial.json',out);print(out,flush=True)
if __name__=='__main__':main()
