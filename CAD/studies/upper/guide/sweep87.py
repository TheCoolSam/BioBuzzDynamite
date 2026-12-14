"""Exact R86 shuttle mesh through staged full stroke, check ribs not just bare guide."""
from cad73 import *
sys.path.insert(0,'/opt/ragnar-workbench/ragnar_native_upper_dec13')
from u31_parts import rails
from u31 import vec,O
U=Path(__file__).parent
source=(U/'tie86.py').read_text().split('out={}')[0]
w={'__file__':str(U/'tie86.py')};exec(source,w);G=w['G']
def geom(s):
 a,b,m=mesh(s,.09,.32);g=fcl.BVHModel();g.beginModel(len(b),len(a));g.addSubModel(a.astype(float),b);g.endModel()
 return g,bb(a),m
def place(M,vv):
 m,b,_=M;u=np.array(vv,dtype=float)
 return fcl.CollisionObject(m,fcl.Transform(u)),b+u
actual=geom(G)
P0=w['arc_strip'](-18,25,105.,108.,22.,10.5)
N0=w['arc_strip'](-18,25,129.,132.,-10.,14.5)
ribs=G-P0-N0
if not hasattr(ribs,'wrapped'):ribs=b.Compound(children=list(ribs))
C=geom(ribs)
rP,rN=RADII.values()
f=scene(v,'Pollen')
q0=atlas({n:g for n,g in f.items()if stock_parts(n)},[-81,-61,169],[60,71,323])
fixed=[(n,(ob(n,g),B))for n,B,g in q0]
PP={}
for pitch in np.linspace(-20,20,41):
 R=rails('Pollen',pitch)
 dx,dz=20.7*vec(22+pitch)
 PP[float(pitch)]=([geom(R[k])for k in ('outlet_1','outlet_-1')],[dx,0,dz])
rows=[]
for s,h in ([(s,0.)for s in np.linspace(0,1,29)]+[(1.,h)for h in np.linspace(0,1,29)]):
 a,B=place(actual,[0.,28.*s,0.]);r=rP+h*(rN-rP)
 env=parts(r,118.-4*h)+fixed
 for k,(g,d) in PP.items():
  env.extend((f'outlet/{k}/{j}',place(o,np.asarray(d)*h))for j,o in enumerate(g))
 nn=min([(gap(a,o),k)for k,(o,f) in env if sep(f,B)<5.]+[(5.,'>=5.')])
 rows.append([float(s),float(h),*nn])
out={'mode_sequence':rows,'minimum':min(rows,key=lambda a:a[2]),'missing_mesh_faces':actual[2],'rib_ball':{}}
for tag,r in RADII.items():
 _,c=(('Pollen',0.)if tag=='Pollen'else ('Nectar',28.))
 a,B=place(C,[0,c,0])
 yr=[]
 for th in np.arange(-27.,55.,.25):
  X,Z=O+(r+48-1.55)*vec(th)
  tr=np.array([X,0,Z]);g=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(tr))
  if sep(B,np.array([tr-r,tr+r]))<7:
   yr.append((gap(a,g),float(th)))
 if not yr: yr=[(7.,None)]
 out['rib_ball'][tag]=min(yr)
print(out['minimum'],out['rib_ball'],flush=True)
(U/'sweep87.json').write_text(json.dumps(out,indent=2))
