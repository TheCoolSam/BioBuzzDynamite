"""Preferred P9 local model: battery case, short motor/loop envelopes, shaft and unsupported landing.
No hardware guarantees; all output HOLD. Uses frozen CAD fixtures.
"""
from outboard import *
from math import atan2
def bboxsolid(B):
 B=np.asarray(B);p=(B[0]+B[1])/2
 return bd.Pos(*p)*bd.Box(*(B[1]-B[0]))
def cylx(x,y,z,r,w):
 return bd.Pos(x,y,z)*bd.Rot(90,0,0)*bd.Cylinder(r,w)
def annulus(x,y,z):
 return cylx(x,y,z,7.,5.)-cylx(x,y,z,4.25,6.)
def belt(a,c,y):
 ax,az=a;bx,bz=c;L=hypot(bx-ax,bz-az); t=degrees(atan2(bz-az,bx-ax))
 def cap(r,w):
  q=bd.Pos((ax+bx)/2,y,(az+bz)/2)*bd.Rot(0,-t,0)*bd.Box(L,w,2*r)
  return q.fuse(cylx(ax,y,az,r,w),cylx(bx,y,bz,r,w))
 return cap(14.415,9)-cap(11.465,11)
def test():
 root=updated(base());leg=json.loads((D/'outboard.json').read_text())['best'][0];m=leg['rear_drive'];x,y,z=m['pose']; L=m['plane']
 lo=-39.5;H=37.; sign=1 if L>0 else -1
 cases=fixtures(root);names=[(a,b)for a,b,q in cases];BB=np.stack([q for a,b,q in cases])
 pack0=scene(root)['K/Pack']
 pack=mv(restore(pack0['key']),np.array(leg['pack_T']));pack.label='Actual K pack case; relocated HOLD'
 packBox=np.array(leg['case_bounds'])
 route=belt((x,z),(lo,H),L)
 stub=cylx(lo,(31*sign+L+8*sign)/2,H,4.66,abs(L-31*sign)+8)
 bearing=annulus(lo,L+8*sign,H)
 pulleys=[cylx(u,L,w,14.415,9)for u,w in ((x,z),(lo,H))]
 mm=np.array([[-18.751,-107.671,-18.751],[18.751,23.501,18.751]])
 motor=bboxsolid(bb(points(vertices(mm),T(x,y,z)@X(0 if L>0 else 180))))
 support=[bboxsolid([[xx-4,132,128],[xx+4,200,136]])for xx in (-24,40)]
 parts=[pack,route,*pulleys,stub,bearing,motor,*support]
 for s,label in zip(parts,['Pack','HTD loop','Motor pulley','Paddle pulley','Stub axle','Bearing reserve','Motor keepout only','Forward seat beam reserve','Rear seat beam reserve']):
  s.label=label+' HOLD'
 def scope(B,threshold=5.):
  ds=distances(np.asarray([B]),BB)[0];order=np.argsort(ds)
  uniq={}
  for i in order:
   if ds[i]>=threshold:break
   uniq.setdefault(names[i][1],[float(ds[i]),*names[i]])
  return list(uniq.values())
 # The up-and-out motion is vertical along this selected pack axis; does not validate connector bend.
 egress=packBox.copy();egress[1,2]+=155.
 notes={'motor_pose':m,'pack_T':leg['pack_T'],'pack_bounds':packBox,'removal_axis':[0,0,1],
 'battery_exit_AABB_candidates_within_5mm':scope(egress),'lower_stub_AABB_candidates_within_5mm':scope(box(stub)),
 'bearing_AABB_candidates_within_5mm':scope(box(bearing)), 'seat_beam_AABB_candidates_within_5mm':{s.label:scope(box(s))for s in support},
 'P4_shaft_axis':[-39.5,37.],'nominal_output_to_belt_plane_y':abs(L-y),
 'absolute_limit':'No actual battery strap/anchors/disconnect, selected mounts, shaft retaining features, or upper module. Seat beams are unanchored envelopes, and cannot attach to the outer guard.'}
 mod=bd.Compound(children=parts);fp=D/'P9-local-HOLD.step';bd.export_step(mod,str(fp))
 notes['step_body_count']=len(bd.import_step(str(fp)).solids())
 assert notes['step_body_count']==len(mod.solids())
 report(D/'witness.json',notes);print(notes,flush=True)
if __name__=='__main__':test()
