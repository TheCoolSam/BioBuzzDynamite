"""GoBILDA Grid-Link paddle hinge witness. Exact stock shape and printed paddle, HOLD."""
from pathlib import Path
import math,numpy as np,json
import build123d as b
from cadbank import box as bbox
U=Path(__file__).parent
grid=b.import_brep(str(U/'3308-0008-0003.brep'))
spro=b.import_brep(str(U/'3307-4008-0010.brep'))
spro=b.Pos(-37.81052,-17.00513,-34.72869)*spro
spro=b.Rot(-90,0,0)*spro
def bx(a,s):return b.Pos(*a)*b.Box(*s)
def vol(o):return sum(s.volume for s in o.solids()) if o is not None else 0.
# Mount face is local radial Z=5. M4 bores align with actual holes y=18±8.
# Shelf and ribs are one replaceable part, not held by chain pins.
base=bx((0,0,7.20),(13.,58.,4.4))
blade=bx((-4.0,0,32.),(5.,58.,49.))
solid=base+blade
# Shallow restraining rails at both lateral edges; largest ball remains on the centerline.
for y in (-25.,25.):
 solid+=bx((-7.4,y,33.),(7.,4.,38.))
for y in (-26.,-10.,10.,26.):
 solid-=b.Pos(0,y,7.2)*b.Cylinder(2.2,8)
assert solid.is_valid and len(solid.solids())==1
solid.label='Single printed paddle • HOLD'
parts=[solid]
for y in (-18.,18.):
 h=b.Pos(0.,y,0.)*grid;h.label='Stock Grid-Link 3308-0008-0003';parts.append(h)
 Hw=b.Pos(0.,y,0.)*spro;Hw.label='Stock 10T sprocket'
R=8./(2*math.tan(math.pi/10))
st=[]
for a in (0,18,36,54,72,90,108,126,144,162,180):
 # Rotate the sprocket and occupied attachment together. Also check alternate boot phase.
 T=b.Rot(0,a,0)*b.Pos(0.,0.,R)
 q=T*solid
 w=[b.Rot(0,a+ph,0)*(b.Pos(0.,y,0.)*spro) for y in (-18.,18.) for ph in (0.,18.)]
 st.append([a,max(vol(q.intersect(p)) for p in w)])
variants={}
for a in (0.,45.,90.):
 T=b.Rot(0,a,0)*b.Pos(0.,0.,R)
 coinc=[T*p for p in parts]
 ww=[b.Rot(0,a,0)*(b.Pos(0.,y,0.)*spro)for y in (-18.,18.)]
 G=b.Compound(children=[*coinc,*ww])
 f=U/f'Grid-Paddle-{int(a)}deg-HOLD.step'
 b.export_step(G,str(f));q=b.import_step(str(f))
 assert len(q.solids())==len(G.solids())
 variants[str(int(a))]=dict(bodies=len(q.solids()),bbox_error=float(abs(bbox(G)-bbox(q)).max()))
out=dict(sprocket=330740080010,grid_link=330800080003,exact_link_flat_volumes=[vol(solid.intersect(x))for x in parts[1:]],pitch_half_chord_mm=R,wrap_sprocket_volumes=st,variants=variants,scope='Local exact paddle structure vs sprocket; no screws, other chain links, chassis, packaging or loaded pickup. Printed-fit test, jam cover, retention and driveway unresolved.')
(U/'grid_paddle.json').write_text(json.dumps(out,indent=2))
print(out,flush=True)
