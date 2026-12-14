"""P4 split paddle + extended P6 bed: nominal support and true solid witness, HOLD."""
import argparse,json
import numpy as np
from math import atan,sqrt,sin,cos,tan,pi
from pathlib import Path
import build123d as b
D=Path(__file__).resolve().parent
R=14.415; TRACK=15.; W=9.; FRONT_X=234.740084975; FRONT_Z=22.; HOME=41.; TOP=47.5; RECESS=.85
def bx(x,y,z,L,w,h):return b.Pos(x,y,z)*b.Box(L,w,h)
def cyl(x,y,z,r,w):return b.Pos(x,y,z)*b.Rot(90,0,0)*b.Cylinder(r,w)
def make_span(pitch_length,rear_z):
    C=(pitch_length-80)/2
    x=FRONT_X-sqrt(C*C-(rear_z-FRONT_Z)**2)
    return x,C
def belt(x,z,y):
    ang=np.degrees(np.arctan2(FRONT_Z-z,FRONT_X-x));L=np.hypot(FRONT_X-x,FRONT_Z-z)
    def cap(r,w):
       q=b.Pos((x+FRONT_X)/2,y,(z+FRONT_Z)/2)*b.Rot(0,-ang,0)*b.Box(L,w,2*r)
       return q.fuse(cyl(x,y,z,r,w),cyl(FRONT_X,y,FRONT_Z,r,w))
    return cap(R,W)-cap(R-2.95,W+2)
def fork(x,reference):
    # Preserve P4 58-mm root, mounting and outside runners at both sides.
    # Open-ended slots leave a center tongue. Add rounds in the same flat tool path.
    s=reference
    start=x-R-2.25
    for y in (-TRACK,TRACK):
        slot=bx((start+37.)/2,y,47.5,37.-start,13.,17.)
        edges=slot.edges().filter_by(b.Axis.Z)
        slot=slot.solids()[0].fillet(2.,edges)
        s=s.cut(slot)
    s=s.cut(bx(11.,0.,49.5,49.,17.,5.7))
    assert s.is_valid and len(s.solids())==1
    return s,start
def support(r,rx,rz,drift=0.):
   xs=np.linspace(36.,0.,361)
   a=np.arctan2(rz-FRONT_Z,FRONT_X-rx); out=[]
   for y in (-TRACK,TRACK):
      effective=np.sqrt(r*r-(abs(y-drift)-W/2)**2)+R
      d=xs-rx
      zz=np.where(d>=effective*np.sin(a),rz-np.tan(a)*d+effective/np.cos(a),rz+np.sqrt(np.maximum(0.,effective**2-d*d)))
      out.append(zz)
   top=TOP-RECESS+r
   return [float(d.min()-top)for d in out],[float(d.max()-top)for d in out], [float(d[-1]-top)for d in out]
def test():
    out=[]
    for pitch in range(520,546,5):
        for rz in np.arange(34.,37.01,.25):
            x,C=make_span(pitch,float(rz))
            ref={}
            for m,r in [('Pollen',35.56),('Nectar',45.974)]:
               observations={str(q):support(r,x,float(rz),q)for q in (0.,-.5,.5,-1.,1.)}
               ref[m]=dict(centered=observations['0.0'],wander=observations)
            worst=min([min(v[0])for p in ref.values()for v in p['wander'].values()])
            highest=max([max(v[1])for p in ref.values()for v in p['wander'].values()])
            if worst<.1 or highest>4.3:continue
            s=42.5-(rz+4.66)
            if s<1.8:continue
            out.append(dict(pitch_length=pitch,rear_X=x,rear_Z=float(rz),center_distance=C,shaft_to_flat_paddle_underside=s,
                  worst_belt_above_paddle_mm=worst,highest_belt_above_paddle_mm=highest,observations=ref))
    out.sort(key=lambda q:(q['highest_belt_above_paddle_mm']-q['worst_belt_above_paddle_mm'], q['pitch_length'],q['highest_belt_above_paddle_mm']))
    return out
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--paddle',type=Path,default=D.parent/'grid-link'/'grid_paddle.py');args=p.parse_args()
    r=test(); assert r
    leading=r[0];x=leading['rear_X'];z=leading['rear_Z']
    source=args.paddle.read_text()
    ns={'b':b};exec(source[source.index('def bx('):source.index('parts=[solid]')],ns)
    paddle=b.Pos(-39.5+8/(2*tan(pi/10)),0,HOME)*b.Rot(0,90,0)*ns['solid']
    local,slot_start=fork(x,paddle)
    volumes=[];dist=[]
    bed=[belt(x,z,y)for y in (-TRACK,TRACK)]
    # Full-width witness for the shared rear bed shaft, not a shaft cut drawing.
    axle=cyl(x,0,z,4.66,90.)
    for d in (0,1,2,4,8,12,24,40,60,80,110,135):
       v=b.Pos(0,0,d)*local
       direct=[v.distance_to(p)for p in bed+[axle]]
       dist.append([d,*direct])
       ints=[]
       for s,gap in zip(bed+[axle],direct):
          w=v.intersect(s) if gap<.01 else None
          ints.append(sum(p.volume for p in w.solids())if w is not None else 0.)
       volumes.append([d,*ints])
    used=[]
    for yg in (-26.,-10.,10.,26.):
       # Preserve circular closure of existing mounting bores in the original root.
       a=b.Pos(-39.5+8/(2*tan(pi/10))+7.20,yg,HOME)*b.Rot(0,90,0)*b.Cylinder(2.20,8.)
       hit=local.intersect(a);used.append(sum(p.volume for p in hit.solids())if hit is not None else 0.)
    m=b.Compound(children=[local,*bed,axle]);file=D/'FORK-LOW-P6-P4-HOLD.step'
    b.export_step(m,str(file));assert len(b.import_step(str(file)).solids())==4
    summary=dict(lead=leading,other_nominal_candidates=r[1:12],aligned_hole_common_volumes_mm3=used,slot_start_X=slot_start,
                stock_paddle_volume_retained_fraction=local.volume/paddle.volume,clearance_data='lift above bottom (mm), left belt, right belt, shaft',
                exact_minimum_gaps_mm=dist,exact_overlaps_mm3=volumes,
                scope='P4 fork and twin continuous bed-loop and shaft envelopes only. Both low-stop balls modeled as rigid lower supports; ±1 mm lateral center offset. Height above paddle means gravity-loaded belt support, not guaranteed friction or immobilization. No mounts, real links/gear/fasteners, shaft extension or full CAD. HOLD.')
    (D/'geometry.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(leading['pitch_length'],x,z,slot_start,dist,volumes,used,flush=True)
if __name__=='__main__':main()
