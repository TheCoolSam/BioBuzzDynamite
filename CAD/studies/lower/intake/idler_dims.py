from pathlib import Path
import build123d as b
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
p=Path('/opt/ragnar-workbench/staging/ragnar_native_lower_products/3418-0006-0008.STEP')
q=b.import_step(str(p))
for s in q.solids():
 print('size',s.volume,s.bounding_box())
 dims={}
 for f in s.faces():
  h=BRepAdaptor_Surface(f.wrapped)
  if h.GetType()!=GeomAbs_Cylinder:continue
  c=h.Cylinder();d=c.Axis().Direction();x=c.Location()
  dims[round(c.Radius(),4)]=(d.X(),d.Y(),d.Z(),x.X(),x.Y(),x.Z())
 print('cylinders',sorted(dims.items(),reverse=True)[:15])
