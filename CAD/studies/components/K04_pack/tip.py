"""K04B.T10. Isolated external guard-post tip test, not substituted into the baseline."""
from edge import *
from screenb import combineB,e
import math
def field():
 combineB()
 rec=json.loads((B/'K04B.json').read_text())
 bolt=supplier('2802-0004-0010')
 q=k.bo(bolt,True)
 seat=max((f for f in bolt.faces()if f.geom_type==k.b.GeomType.PLANE and abs(f.normal_at().Z)>.99999),key=lambda v:v.area)
 top=seat.center().Z
 depth=top-q[0,2]
 assert abs(depth-10.)<.00001 and abs(top+2.20)<1e-6
 part=supplier('2802-0004-0010')
 result={}
 for side,s in (('L',1),('R',-1)):
  for i in range(4):
   tie='Tie'+side+str(i);cap=tie+'_O'
   sku,_,M=rec['placements'][cap]
   assert sku=='2802-0004-0012'
   M=np.array(M);cap_bnd=k.bo(k.move(part,M),True)
   center=np.array([M[0,3],M[2,3]])
   x,z=center
   assert min(math.hypot(a-x,b-z)for a,b,d in rec['board']['Guard'] if d==4.4)<.00001
   t=e.pts('K_'+tie)
   end=max(t[:,1]*s)
   assert abs(end-207.43)<.0001
   r=np.linalg.norm(t[:,[0,2]]-center,axis=1)
   inward=end-s*t[:,1]
   thread=inward[(r>=1.98)&(r<=2.16)&(inward>=-.0001)&(inward<16)]
   assert len(thread)>500
   first=min(thread);last=max(thread)
   assert abs(first)<.0001 and abs(last-9)<.0001
   seat_plane=(M@np.array([0,0,top,1.]))[1]*s
   tip=np.min(cap_bnd[:,1]*s)
   assert abs(seat_plane-210.86)<.00001
   assert abs(tip-200.86)<.00001
   old_tip=min(s*e.bounds('K_'+cap)[:,1])
   result[cap]=dict(before=sku,candidate='2802-0004-0010',same_matrix=M.tolist(),seat_plane=seat_plane,guard_real_model=seat_plane-end,tip_after=tip,thread_end=last,engagement_after=end-tip,unused_after=last-(end-tip),unused_before=last-(end-old_tip),thread_mesh_samples=len(thread))
 print('outer button tests',len(result),'min after',min(x['unused_after'] for x in result.values()),flush=True)
 data=dict(sha256=digest(P/'2802-0004-0010.step'),caps=result,bounding_radius=3.8,nominal_outer_head_margin=6.-3.8,shank_radius_max=2.,through_hole_margin=.2,nominal_tip_dia=3.10,washer_underhead=False,limitations='Catalog geometry only. No tolerance, true lead thread, usable clamping length, friction, loosening, load, or isolation from impact demonstrated. Does not change inner screws.')
 (B/'T10.json').write_text(json.dumps(data,indent=1))
if __name__=='__main__':field()
