from pathlib import Path
import zipfile,tempfile,hashlib,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'ragnar_path_dec13/P10'))
from layout import *
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
base=Path(__file__).parent
items={}
def emit(n,q):
 BRepMesh_IncrementalMesh(q.wrapped,.055,False,.26,True).Perform()
 out=[];faces=[]
 for face in q.faces():
  tr=TopLoc_Location();tri=BRep_Tool.Triangulation_s(face.wrapped,tr)
  if tri is None:print('omitted degenerate surface',n,flush=True);continue
  o=len(out);out.extend([tri.Node(i).Transformed(tr.Transformation()).Coord() for i in range(1,tri.NbNodes()+1)])
  for i in range(1,tri.NbTriangles()+1):
   ia,ib,ic=tri.Triangle(i).Get();faces.append((o+ia-1,o+ib-1,o+ic-1))
 vs=np.array(out);items['v'+n]=vs;items['f'+n]=np.array(faces,dtype=np.int32)
 print(n,len(out),bounds(q,True).round(3),flush=True)
U=b.import_step(str(base.parents[2]/'ragnar_inboard_drive/assets/1120-0001-0048.step'))
emit('U',U)
for stock in ['1120','1040']:
 p=Path('/tmp/j211_'+stock+'.zip')
 if p.exists():
  z=zipfile.ZipFile(p);nm=z.namelist()[0];data=z.read(nm);print('OEM',nm,hashlib.sha256(data).hexdigest(),flush=True)
  with tempfile.TemporaryDirectory() as d:
   m=Path(d)/'oem.step';m.write_bytes(data)
   shaft=b.import_step(str(m))
   for j,e in enumerate(sorted(shaft.solids(),key=lambda x:-x.volume)):
    emit('S'+stock+'_'+str(j),e)
x=247.;z=136.+sqrt(82.5**2-(x-211.)**2)
emit('run',mv(belt(((211.,136.),(x,z))),T(0,-150.5,0)))
np.savez_compressed(base/'stock.npz',**items)
