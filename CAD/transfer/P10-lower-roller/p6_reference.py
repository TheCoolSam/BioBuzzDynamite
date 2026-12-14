"""Compare intake bed to the P4 bottom stop, in the vertical center plane.
Nominal geometric witness, HOLD. Not a ball/drive force, dynamic or 3-D collision test.
Usage: python paddle_entry.py > paddle_entry.json
"""
import json
from math import atan2,cos,sin,tan,sqrt,degrees,atan
BED_REAR=(32.5,27.0)
BELT_TOP_R=14.415
BELT_INNER_EDGE=15.0-9.0/2
BED_SPAN=202.5
BED_FRONT_DROP=5.0
PADDLE_CENTER_X=-39.5
PADDLE_CENTER_Z=41.0
PADDLE_LINK_R=8/(2*tan(3.141592653589793/10))
PADDLE_LOCAL_TIP=56.5
PADDLE_TOP=6.5
TIP=PADDLE_CENTER_X+PADDLE_LINK_R+PADDLE_LOCAL_TIP
LIP_Z=PADDLE_CENTER_Z+PADDLE_TOP

def bed(x,r,rear_raise=0.,rear_x=32.5,span=202.5):
    # The ball is on the centerline, between two belts; their nearest edge is 10.5 mm off axis.
    e=sqrt(r*r-BELT_INNER_EDGE**2)+BELT_TOP_R
    m=-(BED_FRONT_DROP+rear_raise)/sqrt(span**2-(BED_FRONT_DROP+rear_raise)**2)
    a=atan(-m)
    dx=x-rear_x
    if dx >= e*sin(a):
        return BED_REAR[1]+rear_raise+m*dx+e/cos(a)
    return BED_REAR[1]+rear_raise+sqrt(max(0,e**2-dx**2)) if abs(dx)<=e else None

def lip(x,r,bevel_length,bevel_drop):
    # Two finite top segments: flat shelf and optional shallow bevel.
    # Maximize support-circle upper point for each segment analytically.
    segments=[(TIP-49.,LIP_Z,TIP-bevel_length,LIP_Z)]
    if bevel_length:
        segments.append((TIP-bevel_length,LIP_Z,TIP,LIP_Z-bevel_drop))
    candidates=[]
    for x0,z0,x1,z1 in segments:
        if x1<x-r or x0>x+r:continue
        k=(z1-z0)/(x1-x0)
        at=max(x0,min(x1,x+k*r/sqrt(1+k*k)))
        d=abs(x-at)
        if d<=r:
            candidates.append(z0+k*(at-x0)+sqrt(max(0,r*r-d*d)))
    return max(candidates,default=None)

def check(r,L=0.,h=0.,rear_raise=0.,rear_x=32.5,span=202.5):
    def surface(x):return lip(x,r,L,h)
    def conveyor(x):return bed(x,r,rear_raise,rear_x,span)
    lo,hi=TIP-L,TIP+r
    assert surface(lo)>conveyor(lo) and surface(hi)<conveyor(hi)
    for _ in range(50):
        x=(hi+lo)/2
        if surface(x)>conveyor(x):lo=x
        else:hi=x
    cross=(hi+lo)/2
    slope=(surface(cross-.001)-surface(cross))/.001
    # Sample all the way to a ball seated on the flat, not at the beveled tip.
    samples=[cross-i*(cross-(TIP-L))/200 for i in range(201)]
    max_slope=max((surface(x-.001)-surface(x))/.001 for x in samples)
    # At belt lanes the shelf underside is Z42.5. For this screen
    # the closest point to the rear circular belt wrap is the shelf tip/underside.
    radial_gap=sqrt(max(rear_x-TIP,0.)**2+(42.5-(27.+rear_raise))**2)-BELT_TOP_R
    return {'radius':r,'rear_belt_wrap_to_paddle_low_front_radial_clearance_mm':radial_gap,'first_lip_contact_center_x':cross,'first_lip_contact_center_z':surface(cross),
            'first_climb_angle_deg':degrees(atan(slope)),
            'max_climb_angle_deg':degrees(atan(max_slope)),
            'rise_to_flat_mm':surface(TIP-L)-surface(cross),
            'bed_support_delta_5mm_after_first_lip_contact':surface(cross-5)-conveyor(cross-5)}

if __name__=='__main__':
    print(json.dumps({'units':'mm unless stated','tip_x':TIP,'paddle_top_z':LIP_Z,
        'belt_rear_top_z':BED_REAR[1]+BELT_TOP_R,'cases':{k:{'square_front':check(r),'candidate_15mm_by_3p5mm_bevel':check(r,15.,3.5),'bevel_plus_5mm_rear_bed_raise':check(r,15.,3.5,5.),'bevel_raised_and_shifted_rear_465mm_loop':check(r,15.,3.5,5.,42.5,192.5)} for k,r in
        [('Pollen',35.56),('Nectar nominal',45.72),('Nectar field STEP',45.974)]},
        'scope':'Rigid centerline support envelopes only: no pinch, air gap, friction, damping, flexibility, finite rear paddle limit or positive traction proof. Negative conveyor/paddle interference is not inferred from same-height ball support. Field motion and geometry variation require physical witnesses.'},indent=2))
