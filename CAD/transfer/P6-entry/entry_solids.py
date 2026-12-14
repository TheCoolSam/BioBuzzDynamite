"""Build and reimport exact local entry solids. All outputs HOLD."""
import build123d as b, math, json
from pathlib import Path
from paddle_entry import TIP, LIP_Z, BELT_TOP_R, check
D=Path(__file__).parent
def polygon_xz(coords,y,width):
    w=b.Wire.make_polygon([(x,y,z) for x,z in coords],close=True)
    return b.Solid.extrude(b.Face(w),(0,width,0))
def cyl(x,y,z,r,w):
    return b.Pos(x,y,z)*b.Rot(90,0,0)*b.Cylinder(r,w)
def belt(x,z,y,L):
    dx=math.sqrt(L*L-(22-z)**2); fx=x+dx
    angle=math.degrees(math.atan2(22-z,dx))
    def capsule(r,w):
        m=b.Pos((x+fx)/2,y,(z+22)/2)*b.Rot(0,-angle,0)*b.Box(L,w,2*r)
        return m.fuse(cyl(x,y,z,r,w),cyl(fx,y,22,r,w))
    return capsule(BELT_TOP_R,9)-capsule(BELT_TOP_R-2.95,11)
def comparison(name,x,z,L,bevel):
    p=[(TIP-49,LIP_Z-5),(TIP,LIP_Z-5),(TIP,LIP_Z-(3.5 if bevel else 0.))]
    if bevel:p.append((TIP-15,LIP_Z))
    p.append((TIP-49,LIP_Z))
    blade=polygon_xz(p,-29,58); blade.label='P4 blade witness • HOLD'
    pair=[belt(x,z,y,L) for y in (-15,15)]
    def vol(a):return sum(q.volume for q in a.solids()) if a is not None else 0.
    res=[{'belt_plane_y':y,'overlap_mm3':vol(blade.intersect(s)),'clearance_mm':blade.distance_to(s)}for y,s in zip((-15,15),pair)]
    out=b.Compound(children=[blade,*pair]); f=D/(name+'-HOLD.step');assert len(out.solids())==3
    b.export_step(out,str(f));count=len(b.import_step(str(f)).solids());assert count==3
    return {'rear_axle_XZ':[x,z],'front_axle_XZ':[x+math.sqrt(L**2-(z-22)**2),22],
            'nominal_5m_belt_pitch_length':2*L+80,'cad_pair_checks':res,'step_readback_solids':count}
if __name__=='__main__':
    cases={'P6A-stock-bed-square':(32.5,27.,202.5,False),'P6B-raise-only':(32.5,32.,202.5,True),
           'P6C-raised-shifted-bevel':(42.5,32.,192.5,True)}
    results={k:comparison(k,*v) for k,v in cases.items()}
    assert results['P6B-raise-only']['cad_pair_checks'][0]['overlap_mm3']>0.1
    assert results['P6C-raised-shifted-bevel']['cad_pair_checks'][0]['clearance_mm']>2.
    (D/'entry_solids.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps(results,indent=2))
