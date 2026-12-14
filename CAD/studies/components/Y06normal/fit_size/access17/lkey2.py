from pathlib import Path
q=Path(__file__).parent/'drivers.py';exec(q.read_text().split('def probe(')[0].replace("n in ('Motor',) or ",""))
def collision(n,a,b,r=1.75):
 d=b-a;e=np.linalg.norm(d);d=d/e
 Vx=np.cross([0.,0.,1.],d)
 if np.linalg.norm(Vx)<.01:Vx=np.cross([1.,0.,0.],d)
 Vx=Vx/np.linalg.norm(Vx)
 m=np.array([Vx,np.cross(d,Vx),d]).T
 lo=np.minimum(a,b)-r;hi=np.maximum(a,b)+r
 bit=fcl.CollisionObject(fcl.Cylinder(r,e),fcl.Transform(m,(a+b)/2.))
 for k,bb in V.items():
  if k==n or np.any(lo>bb[1])or np.any(hi<bb[0]):continue
  if fcl.collide(bit,get(k),fcl.CollisionRequest(),fcl.CollisionResult()):return k
 return ''
def real(n,L=18.,H=80.,r=1.75):
 ctr=O[n]['B'].mean(0)
 paired=O[n[0]+str((3 if n[0]=="F" else 1)-int(n[1]))]['B'].mean(0);Z=atan2(paired[2]-ctr[2],paired[0]-ctr[0]);results=[];zero=[]
 for u in range(-21,22,3):
  A=Z+radians(u);D=np.array([cos(A),0.,sin(A)]);N=np.array([-sin(A),0.,cos(A)])
  elbow=ctr+D*(8.+L)
  block=collision(n,ctr+8.*D,elbow,r)
  if block:zero.append(block);continue
  for s in [-1,1]:
   ok=[]
   for ang in range(-70,71,5):
    v=np.array([0.,cos(radians(ang))*s,0.])+sin(radians(ang))*N
    if not collision(n,elbow,elbow+H*v,r):ok.append(ang)
   for w in np.split(ok,np.where(np.diff(ok)>5)[0]+1):
    if len(w)>0:results.append((int(w[-1]-w[0]),u,s,int(w[0]),int(w[-1])))
 print(n,L,'max',sorted(results,reverse=True)[:4],'radial misses',set(zero),flush=True)
for mm in (14.,20.,23.,26.,30.,35.,40.,46.):real('F1',L=mm)
