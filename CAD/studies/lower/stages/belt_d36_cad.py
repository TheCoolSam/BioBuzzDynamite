"""Positive-drive D36 single bank in local service coordinates. HOLD: dry-fit not yet authorized."""
import math,json,os
from pathlib import Path
import numpy as np,build123d as b
from shapely.geometry import LineString
O=Path(__file__).parent
R=16*5/(2*math.pi);I=5.5;h=8.849232208738771
th=math.atan2(h,17)-math.asin((R+I)/math.hypot(17,h))
XS=np.arange(42.,246.1,34.);P=[]
def arc(x,y,r,a,b):
 for t in np.linspace(a,b,int(abs(a-b)/.067)+2):
  P.append((x+r*np.cos(t),y+r*np.sin(t)))
for i,x in enumerate(XS):
 arc(x,0.,R,(-math.pi/2 if i==0 else math.pi/2-th),(math.pi/2+th-2*math.pi if i==0 else -math.pi/2 if i==len(XS)-1 else math.pi/2+th))
 if i<len(XS)-1:arc(x+17,h,I,-math.pi/2+th,-math.pi/2-th)
P.append(P[0]);loop=LineString(P)
assert loop.is_simple, 'belt self-intersection'
# 2.1 mm backing envelope only. Teeth extend inward, 3417 flanges straddle the full width.
poly=loop.buffer(1.05, quad_segs=4).simplify(.012,preserve_topology=True)
def ring(path):
 return b.Wire.make_polygon([(x,y,-4.5)for x,y in list(path.coords)[:-1]],close=True)
belt=b.Solid.extrude(b.Face(ring(poly.exterior),[ring(y)for y in poly.interiors]),(0,0,9))
belt.label='5M belt smooth envelope, no teeth';belt.color=b.Color('#d5aa49')
assert belt.is_valid
stock=b.import_brep('/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache/3417-4008-0016.brep')
arr=[belt]
for x in XS:
 v=b.Pos(x,0,0)*stock; v.color=b.Color('#92afc8');v.label='OEM 3417-4008-0016';arr.append(v)
 if x<246:
  q=b.Pos(x+17,h,0)*b.Cylinder(5.3,8);q.color=b.Color('#37b9a9');q.label='Smooth reverse idler envelope only';arr.append(q)
B=b.Compound(children=arr)
bounds=B.bounding_box()
b.export_brep(B,str(O/'D36-positive-belt-row-HOLD.brep'))
(O/'belt_d36_cad.json').write_text(json.dumps(dict(loop_simple=True,pitch_length_mm=loop.length,inside_ring_count=len(poly.interiors),valid_belt=bool(belt.is_valid),belt_volume_mm3=belt.volume,solids=len(B.solids()),bounds=[list(bounds.min),list(bounds.max)],warning='Idler envelope and no belt teeth; no retainer, motor, stock loop sign-off, or pitch/yaw handoff.'),indent=2))
print((O/'belt_d36_cad.json').read_text(),flush=True)
