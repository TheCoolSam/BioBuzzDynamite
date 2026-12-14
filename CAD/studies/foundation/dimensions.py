"""Inspect OEM axial stack, retaining geometry and interface axes, millimetres."""
from cadbank import *
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder,GeomAbs_Plane,GeomAbs_Sphere
def material(s):
 lines=[];planes=[];spheres=[]
 for f in s.faces():
  a=BRepAdaptor_Surface(f.wrapped);t=a.GetType()
  if t==GeomAbs_Cylinder:
   a=a.Cylinder();U=np.array(a.Axis().Direction().Coord());x=np.array(a.Location().Coord())
   u=(np.array([v.center().to_tuple()for v in f.vertices()])@U) if len(f.vertices())else np.array([x@U])
   if U[np.argmax(abs(U))]<0:U=-U;u=-u
   lines.append(np.round(np.r_[a.Radius(),U,x-U*(x@U),u.min(),u.max()],5).tolist())
  if t==GeomAbs_Plane:
   a=a.Plane();U=np.array(a.Axis().Direction().Coord());x=np.array(a.Location().Coord())
   if U[np.argmax(abs(U))]<0:U=-U
   planes.append(np.round(np.r_[U,x@U,f.area],5).tolist())
  if t==GeomAbs_Sphere:
   a=a.Sphere();spheres.append(np.round(np.r_[a.Radius(),a.Location().Coord()],5).tolist())
 return dict(cylinders=[list(t)for t in sorted(set(map(tuple,lines)))],planes=planes,spheres=spheres)
def analyze(k):
 sh=stock(k)
 out=[];print(k,len(sh.solids()),flush=True)
 for i,s in enumerate(sorted(sh.solids(),key=lambda u:-u.volume)):
  q=dict(i=i,volume=s.volume,B=box(s),**material(s));out.append(q)
  c=[(r[0],r[7],r[8])for r in q['cylinders']if np.linalg.norm(r[4:7])<.01 and r[0]>=.8]
  print(i,round(q['volume'],1),np.round(q['B'],4).tolist(),c[:14],flush=True)
 report('profiles/'+k+'_geometry.json',out)
if __name__=='__main__':
 Path('profiles').mkdir(exist_ok=True)
 for k in sys.argv[1:]:analyze(k)

