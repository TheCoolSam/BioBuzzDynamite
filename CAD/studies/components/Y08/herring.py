"""RAGNAR • FTC game piece mechanism, mirrored-helix yaw gears • mm, degrees.
build123d 0.10.0. Transverse module and pressure angle; transverse circular
backlash shared equally. Y shafts, RH about Y: +X at 0°, -Z at 90°.
Stock shaft interfaces, stop bolts and shell mount holes are assembly cuts.
"""
from functools import lru_cache
from math import pi, cos, sin, tan, sqrt, atan, atan2, asin, radians, degrees, hypot
import build123d as b

def profile(z, m, backlash, n_sector=15, hub=26., pressure=20., fillet=.25):
    """Return (root radius, base, tip, pitch, step, end angle, path).
    Path: list of line, circular 3-point arc or involute spline vertices (X,-Z).
    Root corners use tangent circular reliefs (fillet as a multiple of m),
    not generated trochoids. Radii follow transverse addendum m, dedendum 1.25m.
    """
    if z not in (26,32,140): raise ValueError("26T / 32T / 140T pairing only")
    r=m*z/2; pitch=2*pi/z; a=radians(pressure)
    rb=r*cos(a); rf=r-1.25*m; ra=r+m
    c=pi/(2*z)-backlash/(4*r)+tan(a)-a
    ab=lambda radius: sqrt(max(0,(radius/rb)**2-1))
    half=lambda t: c-(t-atan(t))
    f=m*fillet
    # At the fillet centre, the tangent's distance along the base line is
    # displaced by f. Solve for the flank's tangency parameter.
    if rf+f<=rb:
        t=0.; r_join=sqrt((rf+f)**2-f*f); a_join=c
        a_root=c+asin(f/(rf+f))
    else:
        t=(sqrt((rf+f)**2-rb**2)-f)/rb
        if t<0: raise ValueError("Unsupported base-circle transition")
        r_join=rb*hypot(1,t); a_join=half(t)
        a_root=a_join+asin(f/(hypot(1,t)*(rf+f)))
    atip=half(ab(ra))
    assert atip>0 and a_root<pitch/2 and 0<fillet<=.35
    def pt(R,A): return (R*cos(A),R*sin(A))
    def polar_arc(radius, a0, a1):
        return [pt(radius,v) for v in (a0,(a1+a0)/2,a1)]
    def flank(th,side):
        # Outwards path: tangent-root fillet, radial extension if required,
        # then involute. Uniform roll angle; degree of interpolation is set by OCCT.
        u=th+side*a_root; v=th+side*a_join
        x,y=pt(rf+f,u); p=pt(rf,u); q=pt(r_join,v)
        dx=p[0]+q[0]-2*x; dy=p[1]+q[1]-2*y; scale=f/hypot(dx,dy)
        out=[[p,(x+scale*dx,y+scale*dy),q]]
        if r_join<rb: out.append([q,pt(rb,v)])
        rolls=[t+(ab(ra)-t)*i/14 for i in range(15)]
        out.append([pt(rb*hypot(1,w),th+side*half(w)) for w in rolls])
        return out
    count=n_sector if z==0 else z
    if z==0 and (count%2!=1 or not 5<=count<=27 or hub>=rf): raise ValueError("Invalid sector")
    start=-count*pitch/2 if z==0 else pi
    end=start+count*pitch
    path=[]
    for i in range(count):
        th=start+(i+.5)*pitch
        path.append(polar_arc(rf,start if i==0 else th-pitch+a_root,th-a_root))
        path.extend(flank(th,-1))
        path.append(polar_arc(ra,th-atip,th+atip))
        path.extend([vs[::-1] for vs in flank(th,1)[::-1]])
    path.append(polar_arc(rf,end-pitch/2+a_root,end))
    if z==0:
        path.extend([[pt(rf,end),pt(hub,end)],polar_arc(hub,end,start+2*pi),
                     [pt(hub,start),pt(rf,start)]])
    return rf,rb,ra,r,pitch,end,path

def wire_of(path):
    edges=[]
    for vs in path:
        ps=[(x,0.,-u) for x,u in vs]
        if len(ps)==2: e=b.Edge.make_line(*ps)
        elif len(ps)==3:e=b.Edge.make_three_point_arc(*ps)
        else: e=b.Edge.make_spline(ps)
        edges.append(e)
    return b.Wire(edges)

@lru_cache(maxsize=6)
def gear(z, module=1.5, width=12., helix=15., backlash=.52, n_sector=15, bore=0., hub=26., pressure=20., fillet=.25):
    """Return local solid; bore is diameter. Preserve the cached original."""
    rf,rb,ra,r,pitch,end,path=profile(z,module,backlash,n_sector,hub,pressure,fillet)
    section=wire_of(path)
    sign=1 if z==140 else -1
    def frame(y):
        beta=sign*degrees(y*tan(radians(helix))/r)
        return section.moved(b.Pos(0,y,0)*b.Rot(0,beta,0))
    # Smooth through five exact transverse sections per half. The two halves
    # are united at Y=0: no glued-on teeth, split shells or centre groove.
    # All wires share edge order. Do NOT let loft pick a different first
    # tooth when helix twist approaches half a tooth at the pinion tip.
    from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    loft=BRepOffsetAPI_ThruSections(True,False)
    loft.CheckCompatibility(False)
    for i in range(5):loft.AddWire(frame(width*i/8).wrapped)
    loft.Build()
    top=b.Solid(loft.Shape())
    # Sew only exterior faces; the coincident midplane caps are internal.
    faces=[q for h in (top,top.mirror(b.Plane.XZ)) for q in h.faces() if abs(q.center().Y)>1.e-5]
    obj=b.Solid(b.Shell(faces))
    if bore:
        assert 0<bore/2<min(rf,hub)
        obj=obj.cut(b.Solid.make_cylinder(bore/2,width+2,b.Plane(origin=(0,-width/2-1,0),z_dir=(0,1,0))))
    assert len(obj.solids())==1
    return obj.solids()[0]
