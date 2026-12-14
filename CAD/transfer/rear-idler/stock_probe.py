"""Local source check for I01. Do not write caches into the source bank."""
from cadbank import *
import rig,updateframe
from pathlib import Path
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
D=Path(__file__).resolve().parent
def cylinders(s,limit=1.4):
 out=set()
 for f in s.faces():
  a=BRepAdaptor_Surface(f.wrapped)
  if a.GetType()!=GeomAbs_Cylinder:continue
  c=a.Cylinder();r=c.Radius()
  if r<limit:continue
  d=np.array(c.Axis().Direction().Coord());p=np.array(c.Location().Coord());i=abs(d).argmax()
  if abs(d[i])<.999:continue
  z=[v.center().to_tuple()[i]for v in f.vertices()]
  if not z:continue
  out.add(('xyz'[i],*map(lambda a:round(float(a),4),[r,*np.delete(p,i),min(z),max(z)])))
 return sorted(out)
@functools.lru_cache(None)
def source(k):
 f=CACHE/(k+'.brep')
 return bd.import_brep(str(f)) if f.exists()else bd.import_step(str(f.with_suffix('.step')))
def describe():
 stock={}
 for sku in ['1611-0514-4008','3417-4008-0016','2106-4008-1120','2106-4008-1040','1516-4008-0800','2910-0920-4008','2800-0004-0010','2802-0004-0010','1502-0006-0010','1600-0410-0004','1145-0010-0080']:
  ss=source(sku)
  rec=dict(box=box(ss),parts=[])
  for i,s in enumerate(ss.solids()):
   rec['parts'].append(dict(index=i,V=s.volume,box=box(s),cylinders=cylinders(s)))
  stock[sku]=rec
  print(sku,rec['box'].round(4).tolist(),'parts',[(p['index'],round(p['V'],2),p['box'].round(4).tolist())for p in rec['parts'][:8]],flush=True)
  report(D/'evidence/stock_probe.json',stock)
def bay():
 scene=rig.scene(updateframe.updated(rig.base()));rec={}
 for nm,g in scene.items():
  if not nm.startswith(('K/','Y/','P/')):continue
  a,b=rig.bound(g)
  if b[0]<-65 or a[0]>87 or a[2]>95:continue
  rec[nm]=dict(sku=g['sku'],bounds=[a,b],T=g['T'])
  print(nm,g['sku'],np.round(np.r_[a,b],2).tolist(),flush=True)
 report(D/'evidence/landing.json',rec)
if __name__=='__main__':bay();describe()
