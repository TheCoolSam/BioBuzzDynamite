"""Independent point-to-triangle closest surface for a hard ball exterior center, using VTK. Real nearest when sets are nonempty."""
from chain03 import *
from vtkmodules.vtkCommonCore import vtkPoints, reference
from vtkmodules.vtkCommonDataModel import vtkPolyData,vtkCellArray,vtkCellLocator
from vtkmodules.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray
@lru_cache(maxsize=140)
def locator(k):
 v,f=rig.verts(k)
 a=vtkPoints();a.SetData(numpy_to_vtk(np.ascontiguousarray(v,dtype=float),deep=1))
 b=vtkCellArray();b.SetData(3,numpy_to_vtkIdTypeArray(np.ascontiguousarray(f,dtype=np.int64).ravel(),deep=1))
 p=vtkPolyData();p.SetPoints(a);p.SetPolys(b)
 o=vtkCellLocator();o.SetDataSet(p);o.BuildLocator()
 return o
def dist(q,c):
 t=q['T'];p=t[:3,:3].T@(np.asarray(c)-t[:3,3])
 n=[0.,0.,0.];cell=reference(-1);sub=reference(-1);d=reference(-1.)
 locator(q['key']).FindClosestPoint(p,n,cell,sub,d)
 assert d.get()>=0 and cell.get()>=0
 return math.sqrt(d.get()),(t[:3,:3]@n+t[:3,3])
class BallSet:
 def __init__(self,g):
  assert g
  self.g=g;self.n=list(g);self.b=np.asarray([rig.bound(t)for t in g.values()])
 def gap(self,c,r):
  a=np.maximum(0.,np.maximum(self.b[:,0]-c,c-self.b[:,1]))
  d=np.einsum('ij,ij->i',a,a)
  best=np.inf;near=None;pt=None;count=0
  for i in np.argsort(d):
   if d[i]>(best+.00001)**2:break
   k=self.n[int(i)]
   v,p=dist(self.g[k],c);count+=1
   assert v>=math.sqrt(d[i])-.0001
   if v<best:best=v;near=k;pt=p
  assert count and np.isfinite(best)
  return best-r,near,pt,count
def verify():
 d=row();P=BallSet(packed(d,'I03'));out={}
 for name,r in rig.RADII.items():
  res=[]
  for y in [-1.,0.,1.]:
   allq=[]
   for x in np.arange(36.,-.001,-.25):
    c=[x,y,Zbed(r,x,y)]
    g,n,p,num=P.gap(np.asarray(c),r)
    allq.append((x,g,n,p,num,c))
   i=next(i for i,a in enumerate(allq)if a[1]<0)
   checks=[]
   for j in [i-1,i]:
    x,g,n,p,num,c=allq[j]
    k=d[n]['s'];exact=k.distance_to(b.Vertex(*c))-r
    checks.append(dict(n=n,center=c,mesh=g,exact=exact))
   assert checks[0]['exact']>0 and checks[1]['exact']<0
   j0=allq[-1];print(name,y,checks[0]['center'][0],checks[0]['exact'],checks[1]['center'][0],checks[1]['exact'],j0[:3],flush=True)
   res.append(dict(y=y,steps=len(allq),approach_start=allq[0],centered=j0,bracket=checks,pairs=len(d)*len(allq),narrow=sum(a[4]for a in allq)))
  out[name]=res
  report(HERE/'evidence/approach05.json',out)
 out['scope']='Supersedes chain03 approach flags. 36 ascending stock links and rigid balls. Distances to triangles use the VTK cell locator, confirmed on the nearest native solid immediately before and after the first flag. No servo or drive tests.'
 report(HERE/'evidence/approach05.json',out)
if __name__=='__main__':verify()

