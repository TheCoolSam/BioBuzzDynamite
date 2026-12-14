"""OEM orientation and usable shaft flats, units mm. The original bank is read only."""
from stock_probe import *
import numpy as np
from OCP.GeomAbs import GeomAbs_Plane
def planars(s):
 out=[]
 for f in s.faces():
  a=BRepAdaptor_Surface(f.wrapped)
  if a.GetType()!=GeomAbs_Plane:continue
  if f.area<6:continue
  n=np.array(a.Plane().Axis().Direction().Coord())
  out.append([round(f.area,4),np.round(n,6).tolist(),box(f).mean(0).round(5).tolist()])
 return sorted(out,reverse=True)[:18]
def inspect():
 out={}
 for sku in ['2106-4008-1680','1611-0514-4008','2910-0920-4008','3417-4008-0016','1522-0010-0020','1145-0008-0064','2800-0004-0022']:
  m=source(sku)
  s=max(m.solids(),key=lambda h:h.volume)
  c=cylinders(s)
  d=out[sku]=dict(bounds=box(m),main=box(s),flats=planars(s),cyl=[w for w in c if w[1]>=2.1 and w[5]-w[4]>.2],pieces=[box(r)for r in m.solids()])
  print(sku,'body',box(s).round(5).tolist(),'planes',d['flats'][:4],flush=True)
  report(D/'evidence/datums.json',out)
if __name__=='__main__':inspect()
