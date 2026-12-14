"""Check D75 profiles across continuous mode motion plus preserved pitch-dependent moving guide sectors."""
from cad73 import *
sys.path.insert(0,'/opt/ragnar-workbench/ragnar_native_upper_dec13')
from u31_parts import rails
from u31 import vec,O
U=Path(__file__).parent
def raw(o):
 v,f,m=mesh(o,.12,.38);q=fcl.BVHModel();q.beginModel(len(f),len(v));q.addSubModel(v.astype(float),f);q.endModel()
 return q,bb(v)
def sub(q,u):
 M,b=q;u=np.asarray(u,dtype=float)
 return fcl.CollisionObject(M,fcl.Transform(u)),b+u
NN=((22.,104.,-18.,18.,129.,-18.,28.),(22.,105.,-18.,18.,129.,-18.,28.),(22.,105.,-18.,20.,128.,-18.,28.),(14.,109.,-15.,18.,129.,-18.,36.),(14.,109.,-15.,20.,128.,-18.,36.))
def rec(a,b,c):
 return {'guideY':a,'radius':b,'start':c}
rP,rN=RADII.values()
v=updated(base());base_state=scene(v,'Pollen')
fixed=atlas({n:g for n,g in base_state.items()if stock_parts(n)},[-77,-93,150],[40,93,315])
fixed=[(n,(ob(n,g),B))for n,B,g in fixed]
ph={}
for pitch in np.linspace(-20,20,9):
 R=rails('Pollen',pitch)
 bx=20.7*vec(22+pitch)
 ph[float(pitch)]=([raw(R[k])for k in ('outlet_-1','outlet_1')],np.array([bx[0],0.,bx[1]]))
out={}
for py,pr,pa,ny,nr,na,travel in NN:
 P=rec(py,pr,pa);N=rec(ny,nr,na)
 G=[raw(shape(1,j))for j in (P,N)]
 rows=[]
 for u in np.linspace(0,1,21):
  r=rP+(rN-rP)*u
  w=[('P-guide',sub(G[0],[0,travel*u,0])),('N-guide',sub(G[1],[0,travel*(u-1),0]))]
  C=[(k,o)for k,o in parts(r,118.-4*u)]+fixed
  for p,(R,d) in ph.items():
   for j,shape_ in enumerate(R):C.append((f'outlet pitch {p} side {j}',sub(shape_,u*d)))
  mn=(5.,'>=5')
  for name,(x,b) in w:
   for label,(s,z) in C:
    if sep(b,z)<mn[0]:
     g=gap(x,s)
     if g<mn[0]:mn=(g,f'{name}/{label}')
  rows.append([float(u),*mn])
 closest=min(rows,key=lambda w:w[1])
 K=f'{py}/{pr}/{pa}/{ny}/{nr}/{na}/{travel}'
 out[K]=dict(P=P,N=N,travel=travel,minimum=closest,rows=rows)
 print(K,closest,flush=True)
(U/'mode78.json').write_text(json.dumps(out,indent=2))
