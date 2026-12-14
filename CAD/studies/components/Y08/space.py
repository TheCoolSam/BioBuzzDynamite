"""RAGNAR Y08 — mesh and installation screens of existing Y06 + K03 + P12 + H12.
No homing or fabrication claim. See README for assumptions and external dependencies."""
from math import sin,cos,radians,ceil,floor,pi
import numpy as np,fcl,json,sys,os,hashlib
from pathlib import Path
from functools import lru_cache
D=Path(__file__).resolve().parent
base=Path(os.environ.get('Y08_MESH_ROOT','/tmp'))
def paths(q):
 return D if q=='sense' else base/('rgn_'+q)
@lru_cache
def scn(q):
 p=paths(q)
 return json.loads((p/'parts.json').read_text()),np.load(p/'display.npz')
def gap(a,b):
 return float(np.linalg.norm(np.maximum(0,np.maximum(a[0]-b[1],b[0]-a[1]))))
def R(t):
 c=cos(radians(t));s=sin(radians(t))
 return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
def dot(x,j):
 return x@j[:,:3].T+j[:,3]
def fobj(v,f,m):
 b=fcl.BVHModel();b.beginModel(len(f),len(v));b.addSubModel(v.astype(np.float64),f.astype(np.int32));b.endModel()
 return fcl.CollisionObject(b,fcl.Transform(m[:,:3],m[:,3]))
def dist(a,b):
 return float(fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult()))
def ent(tag):
 q,n=tag;tab,lib=scn(q);b=tab[n];M=np.array(b['Stowed'] if 'Stowed' in b else b['M'])
 key=b['id']
 return lib['v'+key].astype(float),lib['f'+key],M,b
@lru_cache(maxsize=120)
def obj(tag):
 v,f,m,_=ent(tag)
 return fobj(v,f,m)
def B(p):
 return np.array(p['Stowed_bounds'] if 'Stowed_bounds'in p else p['bounds'])
def C(n):
 return np.array(scn('sense')[0][n]['M'])
def place(o,M,z=0,a=0,d=np.zeros(3)):
 v=R(a)@M[:,:3];p=M[:,3]+d+np.array([0.,0.,z])
 o.setTransform(fcl.Transform(v,p))
def meshpath():
 n=('sense','Rotor');v,f,m,_=ent(n);o=obj(n);NN=m[:,3]/129.25;ring=obj(('y06teeth','YawGear'))
 v2,f2,rm,_=ent(('y06teeth','YawGear'));print(len(f),len(f2),m,rm,flush=True)
 test={}
 for kind,steps in [('entry',np.linspace(0,8.,161)),('roll',np.linspace(0,360/140,121)),('axial',np.linspace(0.,.65,27)),('inward',np.linspace(0.,.80,33))]:
  ans=[]
  for r in steps:
   a=r if kind=='roll' else 0.
   place(ring,rm,a=a)
   place(o,m,z=r if kind=='axial'else 0.,a=-a*140/32,d=NN*(r if kind=='entry'else -r if kind=='inward'else 0.))
   ans.append([float(r),round(dist(ring,o),6)])
  print(kind,len(ans),min(ans,key=lambda p:p[1]),ans[-1],flush=True)
  test[kind]=ans
 for trans in [0.18,.30,.4]:
  data=[]
  for d in [0.,-.15,-.25,-.50]:
   vals=[]
   for a in np.linspace(0,360/140,31):
    place(ring,rm,a=a);place(o,m,z=trans,a=-a*140/32,d=d*NN);vals.append(dist(ring,o))
   data.append([d,round(min(vals),6)])
  print('stack',trans,data,flush=True);test['stack'+str(trans)]=data
 Path('tooth.json').write_text(json.dumps(test,indent=1))
def scan():
 sense=scn('sense')[0];others={(q,n):B(p)for q in ('k03','y06','h12','p12') for n,p in scn(q)[0].items()}
 results=[];tools=[];distances={};clearance={}
 un=C('Rotor')[:,3]/129.25
 for n,p in sense.items():
  b=B(p);m=C(n);o=obj(('sense',n));vv,ff,m,_=ent(('sense',n));a=dot(vv,m)
  clearance[n]=[round(float(np.linalg.norm(a[:,:2],axis=1).min()),4),round(a[:,2].min(),4),round(a[:,2].max(),4)]
  for tag,tb in others.items():
   q,k=tag
   if k=='YawBase' or (k=='YawGear'and n=='Rotor'):continue
   if gap(b,tb)>10:continue
   y=obj(tag);r=dist(o,y)
   results.append([round(r,4),n,q,k])
  if n not in ('Axial','Clamp0','Clamp1'):continue
  xy=(b[0,:2]+b[1,:2])/2;z=b[0,2]
  tool=fcl.CollisionObject(fcl.Cylinder(3.85,105.),fcl.Transform(np.identity(3),np.r_[xy,z-52.5]))
  box=np.array([np.r_[xy-3.85,z-105.],np.r_[xy+3.85,z]])
  for tag,tb in others.items():
   if gap(box,tb)>8:continue
   r=dist(tool,obj(tag));tools.append([round(r,4),n,*tag])
 print('near',sorted(results)[:18],flush=True)
 print('tools',sorted(tools),flush=True)
 print('radius_min,zmin,zmax',clearance,flush=True)
 Path('space.json').write_text(json.dumps(dict(near=sorted(results),tools=sorted(tools),bounds=clearance),indent=1))
if __name__=='__main__':
 for q in sys.argv[1:]:globals()[q]()
