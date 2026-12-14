"""A mechanical size-change sequencing gauge, not permission to feed through the transition."""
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
P=dict(guideY=22.,radius=105.,start=-18.)
N=dict(guideY=18.,radius=129.,start=-18.)
G=[raw(shape(1,j))for j in (P,N)]
rP,rN=RADII.values()
F=scene(v,'Pollen')
fixed=atlas({n:g for n,g in F.items()if stock_parts(n)},[-77,-93,150],[40,93,315])
fixed=[(n,(ob(n,g),B))for n,B,g in fixed]
PH={}
for pp in np.linspace(-20,20,9):
 R=rails('Pollen',pp)
 bx=20.7*vec(22+pp)
 PH[float(pp)]=([raw(R[k])for k in ('outlet_-1','outlet_1')],np.array([bx[0],0.,bx[1]]))
T=np.linspace(0.,1.,23);F={};sheets=[]
for j,h in enumerate(T):
 c=parts(rP+(rN-rP)*h,118.-4*h)+fixed
 for pitch,(mods,d) in PH.items():
  c.extend((f'outlet {pitch} {i}',sub(m,d*h))for i,m in enumerate(mods))
 F[j]=c
for i,s in enumerate(T):
 line=[];L=28.
 W=[('P guide',sub(G[0],[0,L*s,0])),('N guide',sub(G[1],[0,L*(s-1),0]))]
 for j,h in enumerate(T):
  mn=(5.,'>=5')
  for name,(k,b) in W:
   for t,(o,z) in F[j]:
    if sep(b,z)>=mn[0]:continue
    w=gap(k,o)
    if w<mn[0]:mn=(w,f'{name}/{t}')
  line.append(mn)
 sheets.append(line)
D=np.array([[a[0]for a in row]for row in sheets]);reach={}
for i in range(len(T)):
 for j in range(len(T)):
  if D[i,j]<2.:continue
  if i==j==0:reach[i,j]=([(.0,.0)],D[i,j]);continue
  opts=[(p,m)for a in ((i-1,j),(i,j-1),(i-1,j-1))if a in reach for p,m in [reach[a]]]
  if opts:
   p,m=max(opts,key=lambda x:x[1]);reach[i,j]=(p+[(float(T[i]),float(T[j]))],min(m,D[i,j]))
last=len(T)-1;good=reach.get((last,last))
sep2=lambda row: min(row)
# Positive if first run the slider fully, then set the compression and roller state; reverse order on reverse transition.
dwelling=dict(slide_min=sep2(D[:,0]),then_upper_min=sep2(D[-1,:]))
report=dict(grid=T.tolist(),clearances=sheets,monotone=good,single_dwell=dwelling)
print('dwell',dwelling,'monotone',good,flush=True)
(U/'phase80.json').write_text(json.dumps(report,indent=2))
