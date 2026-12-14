"""Narrow shared first rotating paired-wheel station. Necessary R53 and yaw-clash witness, not mounted."
"""
from pair_util import *
from rig import bound
import math
def test_pair():
 out={}
 for tag,r0 in RADII.items():
  d0=scene(v,tag);retain=atlas({m:g for m,g in d0.items()if stock_parts(m)},[-100,-100,150],[100,100,224])
  fixed0={n:g for n,g in d0.items() if n.startswith(('K/','P/','Y/')) and g['unit']!='tower'}
  fixed0={n:g for n,g in fixed0.items() if sep(bound(g),np.array([[-94,-94,149.5],[94,94,213]]))<4}
  af={k:(bound(g),obj(g))for k,g in fixed0.items()}
  # Conservative closed top envelope tested against all 291 actual yaw poses.
  _,(_,_,Y,_)=__import__('fixed46').features(r0,16,16,120.,6.5)
  static=[cyl([0,s*Y,134.585],[1,0,0],14.415,9.)for s in(-1,1)]
  def swing(gh,a):
   solid,B0=gh;A=Z(a)[:3,:3]
   fcl_t=solid.getTransform()
   copy=fcl.CollisionObject(solid.collisionGeometry() if hasattr(solid,'collisionGeometry') else solid.collision_geometry, fcl.Transform(np.ascontiguousarray(A@solid.getRotation()),np.ascontiguousarray(A@solid.getTranslation())))
   p=np.array(list(itertools.product(*B0.T)))@A.T
   return copy,np.array([p.min(0),p.max(0)])
  zz=np.arange(146,210,.025)
  pt=np.column_stack([np.zeros(len(zz)),np.zeros(len(zz)),zz])
  # Keep constant true center up to inherited turn region.
  h=.442 if r0<40 else .713
  M=[]
  for z in (169.,170.,171.,172.,173.,174.):
   s=alter(0,z,r0,90.,0.,16.,7.2)
   cov=cP(r0,s,pt,16.);g=np.flatnonzero(cov>=1.5)
   pieces=[(k,c) for vv in s.values() for k,c in vv.items()if k in ('wheel','axle','brg')]
   body_clear=min(score(c,retain)for k,c in pieces)
   R0=14.415;lower=r0-.5+R0-np.hypot(r0-6.5+1.5+R0,np.maximum(0,zz-134.585))
   j=np.flatnonzero((lower>=1.5)&(cov>=1.5))
   x=zz[g[[0,-1]]].tolist()if len(g)else None
   w=zz[j[[0,-1]]].tolist()if len(j)else None
   meets=dict(z=z,ball_center_range=x,shared=w,shared_mm=w[1]-w[0]if w else 0.,body_clear=body_clear,
     vertical_actual_min=min(c[1][0][2]for k,c in pieces),yaw_hard_aabb_min_gap_to_belt_top=min(c[1][0][2]for k,c in pieces)-149.)
   if z==170.:
    # Clearance witness rotates original hardware boxes, then plunges conservative bodies into overlap filtering.
    worst=[99.,None,None]
    for a in range(-145,146):
     T=Z(a)
     for vs in s.values():
      off=T[:3,:3]@vs['axis'];wc=T[:3,:3]@vs['at']
      geom=[('wheel',cyl(wc,off,16,16)),('shaft',cyl(wc+14*off,off,4.66,26)),('brg',cyl(wc+24*off,off,7.5,5))]
      for k,(g,B) in geom:
       for n,(F,o) in af.items():
        if sep(B,F)>=min(4.,worst[0]): continue
        e=gap(g,o)
        if e<worst[0]:worst=[e,a,n+'/'+k]
    meets['yaw_nearest_fixed_below_4mm']=worst
   M.append(meets)
  out[tag]=M
  print(tag,M,flush=True)
 (U/'first54.json').write_text(json.dumps(out,indent=2))
(U/'first54.json').write_text('') if False else None
if __name__=='__main__':
 # debug logging above; retain final results with stdout captured by wrapper.
 test_pair()
