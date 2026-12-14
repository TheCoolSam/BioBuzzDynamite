"""P10 lower handoff: analytic fixed-gap vs no-spring floating powered roller.
This solves a geometric contact condition only. It does not imply tread stiffness, supported loads or positive feeding.
"""
from p6_reference import bed,lip,check
from math import hypot, sqrt, atan2, degrees
from pathlib import Path
import json
D=Path(__file__).parent
SIZES={'Pollen':35.56,'Nectar':45.974}
def ball(x,r):
 return max(bed(x,r,5.,42.5,192.5) or 0,lip(x,r,15.,3.5) or 0)
def touch(A,L,Q,R):
 x,z=Q;ax,az=A;dx,dz=x-ax,z-az;d=hypot(dx,dz)
 if d>R+L or d<abs(R-L) or d<1e-6:return None
 m=(L*L-R*R+d*d)/(2*d);h=sqrt(max(0,L*L-m*m))
 points=[(ax+(m*dx-i*h*dz)/d,az+(m*dz+i*h*dx)/d) for i in (-1,1)]
 good=[p for p in points if p[0]<ax and p[1]>z and abs(p[0]-x)<45]
 return max(good,key=lambda p:p[1]) if good else None
def trace(A,L,r,wheel=24,compression=3.,lane=4.):
 start=check(r,15.,3.5,5.,42.5,192.5)['first_lip_contact_center_x']+4
 # Run until the ball is centered at the pickup axis, not merely the first contact point.
 xs=[start*(1-i/40)for i in range(41)]
 out=[]
 for x in xs:
  z=ball(x,r);R=sqrt(r*r-lane*lane)+wheel-compression
  u=touch(A,L,(x,z),R)
  if not u:return None
  theta=degrees(atan2(u[1]-A[1],A[0]-u[0]))
  alpha=degrees(atan2(x-u[0],u[1]-z))
  out.append([x,z,*u,theta,alpha])
 return out
def main():
 out=[]
 # Short stock-pattern arm spans and viable attachment locations.
 for ax in (72.,80.,88.,96.,104.,112.):
  for az in (136.,144.,152.,160.):
   for L in (40.,48.,56.,64.,72.):
    rows={name:trace((ax,az),L,r)for name,r in SIZES.items()}
    if any(v is None for v in rows.values()):continue
    q=[s for v in rows.values()for s in v]
    if any(abs(s[4])>32 or abs(s[5])>42 for s in q):continue
    if any(s[3]<125. or s[3]>179 for s in q):continue
    out.append(dict(anchor=[ax,az],span=L,score=max(abs(s[5])for s in q),angle_bounds=[min(s[4]for s in q),max(s[4]for s in q)],
                    endpoint_by_size={name:[v[0],v[-1]] for name,v in rows.items()},samples=rows))
 out.sort(key=lambda q:(q['score'],abs(q['anchor'][0]-80),q['span']))
 # At X=30, solve the vertical-only contact range for a common center. Empty intersection isn't a general proof about angled mounts.
 intervals={}
 for name,r in SIZES.items():
  z=ball(30.,r);d=sqrt(r*r-4*4)+24
  intervals[name]=[z+d-6.,z+d-2.]
 data=dict(fixed_axis_directly_above_X30_center_Z_demand=intervals,
   common_fixed_center_exists=max(x[0]for x in intervals.values())<=min(x[1]for x in intervals.values()),eligible=len(out),witnesses=out[:15],
   row='ball X,Z; roller X,Z; link angle; approach angle. Lane nearest tire face 4 mm from ball centerline; common nominal 3 mm projected overlap for the floating trace.')
 (D/'floating.json').write_text(json.dumps(data,indent=1)+'\n')
 print(intervals,len(out),[q['anchor']+[q['span'],q['score']]for q in out[:6]],flush=True)
if __name__=='__main__':main()
