"""RAGNAR | shared rigid transforms, Build123d part instances and compact WIP caches.
Recreate from source and the pinned stock on each cold run, never trust an external binary cache.
"""
from pathlib import Path
import os,sys,json,io,hashlib,zlib,math,collections,functools
import numpy as np,build123d as bd
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopTools import TopTools_FormatVersion
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Trsf
from OCP.TopLoc import TopLoc_Location
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
ROOT=Path(__file__).resolve().parent
Q=ROOT/'base';H=Q/'ragnar_hood_dec12';Y=Q/'ragnar_yaw_dec12'
CACHE=ROOT/'cache'
BANK=ROOT/'stand'
def mat(t=None):
 a=np.eye(4)
 if t is None:return a
 if hasattr(t,'wrapped'):
  f=t.wrapped.Transformation()
  a[:3]=[[f.Value(i,j) for j in (1,2,3,4)] for i in (1,2,3)]
 else:a[:3]=np.array(t)[:3]
 return a
def T(x=0,y=0,z=0):
 t=mat();t[:3,3]=(x,y,z);return t
def rot(k,deg):
 a=mat();i=(k+1)%3;j=(i+1)%3;c=math.cos(math.radians(deg));s=math.sin(math.radians(deg))
 a[i,i]=a[j,j]=c;a[j,i]=s;a[i,j]=-s
 return a
def X(d):return rot(0,d)
def Yrot(d):return rot(1,d)
def Z(d):return rot(2,d)
def about(a,r):
 p=T(*a);return p@r@np.linalg.inv(p)
def trsf(t):
 a=gp_Trsf();a.SetValues(*np.asarray(t)[:3].ravel());return a
def mv(s,t):return bd.Compound.cast(s.wrapped.Moved(TopLoc_Location(trsf(t))))
def box(s):
 q=Bnd_Box();BRepBndLib.AddOptimal_s(s.wrapped,q,False,False);return np.array(q.Get()).reshape(2,3)
def points(v,t):return v@np.asarray(t)[:3,:3].T+np.asarray(t)[:3,3]
def bb(v):return np.array([v.min(0),v.max(0)])
def ext(u):return np.array([np.min([g[0]for g in u],axis=0),np.max([g[1]for g in u],axis=0)])
def Rpath(k):return BANK/(k+'.brepz')
def save(s,k):
 p=Rpath(k);buf=io.BytesIO()
 BRepTools.Write_s(s.wrapped,buf,False,False,TopTools_FormatVersion.TopTools_FormatVersion_CURRENT)
 p.write_bytes(zlib.compress(buf.getvalue(),2))
def restore(k):
 a=TopoDS_Shape()
 BRepTools.Read_s(a,io.BytesIO(zlib.decompress(Rpath(k).read_bytes())),BRep_Builder())
 return bd.Compound.cast(a)
def mesh(s,lin=.09,ang=.3):
 # OCCT face tessellation in the true local datum. Save orientation for dark rendering.
 BRepMesh_IncrementalMesh(s.wrapped,lin,False,ang,True).Perform()
 vs=[];fs=[];miss=0;exp=TopExp_Explorer(s.wrapped,TopAbs_FACE)
 while exp.More():
  face=TopoDS.Face_s(exp.Current());exp.Next()
  loc=TopLoc_Location();tri=BRep_Tool.Triangulation_s(face,loc)
  if tri is None:miss+=1;continue
  tr=loc.Transformation();o=len(vs)-1
  vs.extend(tri.Node(i).Transformed(tr).Coord()for i in range(1,tri.NbNodes()+1))
  rev=face.Orientation()==TopAbs_REVERSED
  for i in range(1,tri.NbTriangles()+1):
   a,b,c=tri.Triangle(i).Get();fs.append((o+a,o+c,o+b)if rev else(o+a,o+b,o+c))
 return np.array(vs),np.array(fs,np.int32),miss
def loadjson(p):return json.loads(Path(p).read_text())
def report(p,o):Path(p).write_text(json.dumps(o,indent=1,default=lambda x:x.tolist() if hasattr(x,'tolist')else str(x))+'\n')
def rgb(c):
 if isinstance(c,str)and c.startswith('#') and len(c)==7:return c
 return {'bolt':'#8399ac','silver':'#bacada','plate':'#577485','shaft':'#b4c4cd','gunmetal':'#46677d','black':'#25323d','metal':'#92acba','rubber':'#d0ac63','dark':'#37566c','amber':'#fab650','guide':'#29afa5','aqua':'#37bebb','rev':'#343f5d','cheek':'#657c90','guard':'#425668','shim':'#87959f','motor':'#546b7b','tire':'#394752'}.get(c,'#94a6b3')
class Catalog:
 def __init__(self,group):
  self.group=group;self.spec={};self.old={};self.sources={};self.n=0;self.refs=[];self.hist={}
  BANK.mkdir(exist_ok=True)
 def lib(self,group,folder=None):
  if group not in self.sources:
   loc=Path(folder) if folder else Q/'exchange'/group
   self.sources[group]=(loadjson(loc/'parts.json'),np.load(loc/'display.npz'))
  return self.sources[group]
 def add(self,name,solid,t=None,sku='',kind='custom',unit='ground',color='#8098ac',idkey=None,prior=None,info='',check=False,options=None):
  assert name not in self.spec,name
  tr=mat(t)
  if abs(np.linalg.det(tr[:3,:3])-1.)>1e-6:raise ValueError((name,tr))
  if idkey is None:idkey=id(solid);self.refs.append(solid)
  if idkey not in self.old:
   key=f'{self.group}_{len(self.old):03d}';self.old[idkey]=key
   save(solid,key)
   missing=0;origin='OCC'
   if prior:
    group,num=prior;_,archive=self.lib(group)
    v,f=archive['v'+str(num)],archive['f'+str(num)];origin=str(group)+'/'+str(num)
   else:v,f,missing=mesh(solid)
   v=np.asarray(v,np.float32);f=np.asarray(f,np.int32)
   assert np.isfinite(v).all() and len(f)
   np.savez_compressed(BANK/(key+'.npz'),v=v,f=f)
   bounds=bb(v)
   self.hist[key]=dict(bounds=bounds,triangles=len(f),missing=missing,source=origin,solids=len(solid.solids()))
  key=self.old[idkey]
  if check or name in ['YawGear','YawPin','YawBase','RingInner','Deck','Body']:
   bounds=box(mv(solid,tr))
  else:bounds=None
  self.spec[name]=dict(key=key,sku=sku or name,unit=unit,kind=kind,col=rgb(color),T=tr,B=bounds,info=info,alt=options or {})
 def finish(self):
  report(BANK/(self.group+'.json'),self.spec);report(BANK/(self.group+'_components.json'),self.hist)
  print('SOLID BANK',self.group,len(self.spec),'placements',len(self.hist),'unique bodies/assemblies',sum(x['missing']for x in self.hist.values()),'missing tessellations in derivative display',flush=True)
def readgroup(key):return loadjson(BANK/(key+'.json'))
def verts(key):
 with np.load(BANK/(key+'.npz')) as g:return g['v'],g['f']
def stock(sku):
 file=CACHE/(sku+'.step');dst=file.with_suffix('.brep')
 if dst.is_file():return bd.import_brep(str(dst))
 if not file.is_file():raise FileNotFoundError(file)
 a=bd.import_step(str(file));bd.export_brep(a,str(dst));return a
def hullbounds(t):
 v,f=verts(t['key']);return bb(points(v,t['T']))
def stagebounds(spec):
 out={}; vs={}
 for n,q in spec.items():
  k=q['key'];tr=q['T']
  if k not in vs:vs[k]=verts(k)[0]
  out[n]=bb(points(vs[k],tr))
 return out
