"""Rigid dual-profile inlet block with one Y translation: validate inactive guide pockets before making CAD."""
from cad73 import *
U=Path(__file__).parent
J=json.loads((U/'cad74.json').read_text())
def rg(X,Y,s):
 T=np.eye(4);T[1,3]=Y
 o,b,m=X;g=fcl.CollisionObject(s,Ftr(T))
 return g,b+[0,Y,0]
def fullmode(tag,r,T):
 Q=parts(r,T)
 V=scene(v,tag);env=atlas({n:g for n,g in V.items()if stock_parts(n)},[-76,-74,147],[72,74,307])
 for n,P,g in env:
  Q.append((n,(ob(n,g),P)))
 return Q
W={n:fullmode(n,r,118. if n=='Pollen'else 114.)for n,r in RADII.items()}
def nb(s):
 V,T,m=mesh(s,.1,.32);M=fcl.BVHModel();M.beginModel(len(T),len(V));M.addSubModel(V.astype(float),T);M.endModel()
 return M,bb(V)
def metric(n,g,bb,j):
 # Check inactive rail through both the verified feed trajectory and the relevant Rhino-following arc.
 vv=[]
 for k,(G,Z) in W[n]:
  if sep(bb,Z)<5:vv.append((gap(g,G),k))
 r=RADII[n]
 q=j['path']
 E=np.vstack((q,O+(48+r-1.5)*vec(np.arange(-26.,26.,1.))))
 val=99.
 for p in E:
  T=np.array([p[0],0,p[1]])
  B0=np.array([T-r,T+r])
  if sep(B0,bb)<5:
   ball=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(T));val=min(val,gap(g,ball))
 return min(vv,default=(5.,'>=5.')),val
out=[]
Ref={j:J[j]['picked'] for j in ('Pollen','Nectar')}
Choices={j:[]for j in Ref}
for from_,target,sign in [('Pollen','Nectar',1),('Nectar','Pollen',-1)]:
 for j in J[from_]['all']:
  S=shape(1,j);G,P=nb(S)
  for L in (26.,28.,30.,32.,34.,36.,38.,40.,42.):
   off=np.array([0.,L*sign,0.])
   u=metric(target,fcl.CollisionObject(G,fcl.Transform(off)),P+off,Ref[target])
   Choices[from_].append((L,j,u))
for a in Choices['Pollen']:
 for b in Choices['Nectar']:
  if a[0]!=b[0]:continue
  out.append(dict(travel=a[0],p=[a[1][k]for k in ('guideY','radius','start')],n=[b[1][k]for k in ('guideY','radius','start')],inactive_in_N=a[2],inactive_in_P=b[2]))
def key(r):
 return min(r['inactive_in_N'][0][0],r['inactive_in_N'][1],r['inactive_in_P'][0][0],r['inactive_in_P'][1])
out.sort(key=lambda r:-key(r))
why=[a for a in out if key(a)>=2]
print('count',len(out),'fully pass',len(why),'best',out[:6],flush=True)
(U/'dual75_quick.json').write_text(json.dumps(dict(count=len(out),passes=len(why),best=out[:45]),indent=2))
