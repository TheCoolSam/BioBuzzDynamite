from rig import *
from updateframe import updated
import json
from pathlib import Path
from diagonal_feed import cyl
import build123d as b
s=scene(updated(base()))
r={}
for x in (-51.5,-39.5):
 for z in (37.,65.,75.,112.):
  res={}
  for k,axis,y,w,radius in [('pulley right',True,-18,12,14.9),('pulley left',True,18,12,14.9),('motor reserve',True,70,74,18.8)]:
   g=b.Pos(x,y,z)*b.Rot(90,0,0)*b.Cylinder(radius,w)
   m,B=cyl([x,y,z],[0,1.,0],radius,w)
   res[k]=[n for n,Q in s.items()if n.startswith('K/')and sep(B,bound(Q))<.1 and gap(m,obj(Q))<0]
  r[f'X{x} Z{z}']=res
Path(__file__).with_name('low_search.json').write_text(json.dumps(r,indent=2)); print(r)
