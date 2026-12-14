"""Search one structural tie connecting two indexed, always-seated guide inserts; nothing for fabrication."""
from cad73 import *
U=Path(__file__).parent
P={'guideY':22.,'radius':105.,'start':-18.}
N={'guideY':18.,'radius':129.,'start':-18.}
L=28.
rP,rN=RADII.values()
def prism(p,q,a,b):
 p,q=np.array(p),np.array(q);c=(p+q)/2.;t=q-p;t/=np.linalg.norm(t)
 z=t;x=np.cross([0.,1.,0.],z);x/=np.linalg.norm(x);y=np.cross(z,x)
 F=np.column_stack((x,y,z));sz=np.array([a,b,np.linalg.norm(q-p)+1.])
 h=(abs(F)@sz)/2.
 return fcl.CollisionObject(fcl.Box(*sz),fcl.Transform(F,c)),np.array([c-h,c+h])
v0=scene(v,'Pollen')
FF=atlas({n:g for n,g in v0.items()if stock_parts(n)},[-78,-31,224],[7,75,318])
FIX=[(n,(ob(n,g),z))for n,z,g in FF]
def beam(x,z,m,add):
 y0=N['guideY']-L+5+add;y1=P['guideY']+2+add
 return box([x,(y0+y1)/2,z],[m,y1-y0+7.,7.])
def touch(j,a,y):
 X=O+(j['radius']+9.5)*vec(a)
 return np.array([X[0],y,X[1]])
def centrepath(r,n):
 a=np.arange(-27.,52.,2.)
 pts=O+(48+r-1.55)*vec(a)
 return [fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(np.array([x,0.,z])))for x,z in pts]
balls={n:centrepath(r,n)for n,r in RADII.items()}
RR=[]
for xp,zp,ap,an,w in itertools.product((-61.,-57.,-53.,-49.,-45.),(265.,271.,277.,283.,289.),(18.,22.,26.,30.),(18.,22.,26.,30.),(6.,8.)):
 best=(5.,'>=5')
 for u in (0.,.25,.5,.75,1.):
  rt=rP+(rN-rP)*u;offset=L*u
  side=(0.,offset,0.)
  q0=touch(P,ap,P['guideY']+5.)+side
  q1=touch(N,an,N['guideY']+5.-L)+side
  t0=np.array([xp,q0[1],zp]);t1=np.array([xp,q1[1],zp])
  B=[('P extension',prism(q0,t0,6.,3.43)),('N extension',prism(q1,t1,6.,3.43)),('tie',beam(xp,zp,w,offset))]
  J=FIX+parts(rt,118.-4.*u)
  if u in (0.,1.):
   J=J+[(f'arc ball {i}',(ball,np.array([ball.getTranslation()-rt,ball.getTranslation()+rt])))for i,ball in enumerate(balls['Pollen'if u==0 else 'Nectar'])]
  for n,(g,b) in B:
   for c,(p,bb) in J:
    d=sep(b,bb)
    if d<best[0]:
     dd=gap(g,p)
     if dd<best[0]:best=(dd,f'{n}/{c} {u}')
  if best[0]<2:break
 if best[0]>=2.:
  RR.append(dict(x=xp,z=zp,angles=[ap,an],width=w,minimum=best,travel=L,shapeP=P,shapeN=N))
RR.sort(key=lambda r:(-r['minimum'][0],abs(r['x']),abs(r['angles'][0]-r['angles'][1])))
print(len(RR),RR[:5],flush=True)
(U/'brace82.json').write_text(json.dumps(RR[:45],indent=2))
