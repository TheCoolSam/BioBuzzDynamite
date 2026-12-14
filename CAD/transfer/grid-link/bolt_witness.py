"""Conservative inside screw-head clearance on the real Grid-Link turning over the stock 10T sprocket."""
import build123d as b
import math,json
from pathlib import Path
from cadbank import box as bbox,CACHE
U=Path(__file__).parent
stock=b.import_brep(str(CACHE/'2802-0004-0008.brep'))
dims=bbox(stock)
# Isolate fastener head bounds from OEM mass geometry by its radial silhouette,
# then use product-head conservative geometry below the locally known Z=4.26 face.
ref=b.import_brep(str(U/'3307-4008-0010.brep'))
spro=b.Rot(-90,0,0)*(b.Pos(-37.81052,-17.00513,-34.72869)*ref)
R=8/(2*math.tan(math.pi/10))
checks=[]
for radius in (3.5,3.8,4.0):
 for height in (1.5,2.0,2.5):
  W=[]
  for a in (0.,):
   t=b.Rot(0,a,0)
   E=[]
   for y in (-18.,18.):
    P=b.Pos(0,y,0)*spro
    for yy in (y-8.,y+8.):
     head=t*(b.Pos(0,yy,R+4.26-height/2.)*b.Cylinder(radius,height))
     for phase in (0.,9.,18.,27.):
      hit=head.intersect((b.Rot(0,a+phase,0)*P))
      E.append(sum(s.volume for s in hit.solids())if hit else 0.)
   W.append(max(E))
  checks.append(dict(under_tab_head_radius=radius,height=height,maximum_overlap_mm3=max(W)))
out=dict(nominal_inner_tab_Z=4.26,OEM_2802_0004_0008_stock_bbox=dims.tolist(),checks=checks,scope='Head envelope only, no washers/nuts, exact 10T sprocket, no neighboring links or printed-fit assertion')
(U/'bolt_witness.json').write_text(json.dumps(out,indent=2));print(out,flush=True)
