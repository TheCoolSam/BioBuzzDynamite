"""Shared R54 entrance with two real 32 mm Gecko assemblies, centered 16T throat. CFD not performed."""
import json,sys
from pathlib import Path
import numpy as np,build123d as b
D=Path(__file__).parent
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from cadbank import box as bounds
wheel=b.import_brep('/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache/3632-4008-0032.brep')
S=wheel.bounding_box().center()
wheel=wheel.moved(b.Location((-S.X,-S.Y,-S.Z)))
# Imported wheel's source axis is its 16mm short dimension. Map it to global Y.
sizes=wheel.bounding_box().size
if sizes.X<20: wheel=wheel.rotate(b.Axis.Z,90)
if sizes.Z<20: wheel=wheel.rotate(b.Axis.X,90)
assert wheel.bounding_box().size.Y<20
def CY(p,r,w):return b.Plane(origin=tuple(p),z_dir=(0,1,0)).location*b.Cylinder(r,w)
for tag,r in [('Pollen',35.56),('Nectar',45.974)]:
 a=b.import_brep(str(D/f'R53-{tag}-centered-throat-HOLD.brep'))
 parts=[a];z=169.
 for s in (-1,1):
  x=s*(r+16-7.2);W=b.Pos(x,0,z)*wheel;W.label='OEM Gecko entrance roller';W.color=b.Color('#6ea5b7');parts.append(W)
  parts.append(CY([x,s*14,z],4.66,26))
  parts.append(CY([x,s*24,z],7.5,5))
 C=b.Compound(children=parts)
 b.export_brep(C,str(D/f'R56-{tag}-first-contact-with-throat-HOLD.brep'))
 print(tag,bounds(C).tolist(),flush=True)
