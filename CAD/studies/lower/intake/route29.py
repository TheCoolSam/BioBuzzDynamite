"""Above/below opposed diagonal guides, worksheet route with exact fixture/model tests.
Not a released design: not a feed dynamics or assembly validation.
"""
from diagonal_feed import *
from scipy.optimize import brentq
def xyz(r,x,turn=30.):
 z=r+7.
 if x>=148.:return z+(r+43.-z)*(float(np.clip((x-148)/60,0,1))),-math.degrees(math.atan2(36.,60.))
 if x>=turn:return z,0.
 return z+turn-math.sqrt(max(0.,turn*turn-(turn-x)**2)),math.degrees(math.asin(1-x/turn))
def route(r):
 x=np.arange(208.,0.,-.3);z=[xyz(r,q)[0]for q in x]
 rel=np.column_stack([x,np.zeros(len(x)),z])
 return np.vstack([rel,np.column_stack((np.zeros(275),np.zeros(275),np.linspace(r+37.,155.,275)))])
def cov(r,pts,V,hole,res=1.5):
 assert [v['at'].shape for v in V.values()]==[(3,),(3,)]
 out=[]
 for axis,d in [(v['axis'],v['at'])for v in V.values()]:
  rs=[]
  for j in (-1.,0.,1.):
   rel=pts-d+np.array([0,j,0])
   ax=rel@axis
   ar=np.maximum(0,np.abs(ax)-7.8)
   rho=np.linalg.norm(rel-ax[:,None]*axis,axis=1)
   # Sphere's effective radius accounting for ball hole and conservative
   # wheel tread loss; add per-contact radial setting allowance.
   eff=np.sqrt(np.maximum(0,(r-hole)**2-ar**2))+15.5
   rs.append(eff-rho-.4)
  out.append(np.min(rs,axis=0))
 return np.minimum(*out)
def test_ball(pts,r,q):
 trouble=[]
 for i,p in enumerate(pts[::3]):
  a=box(p,[2*r,2*r,2*r])[1]
  names=[]
  for n,b,o in q:
   if sep(a,b)>2.0:continue
   sdf=gap(fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(p.astype(float))),ob(n,o))
   if sdf<2.:names.append((n,sdf))
  if names:trouble.append((i*3,p.tolist(),names))
 return trouble
def setup_case(v,k,r):
 d=scene(v,k)
 d={n:q for n,q in d.items()if n.startswith(('K/','Y/','P/'))}
 return atlas(d,[-46,-92,-2],[228,92,197])
def make_station(c,ang,slant,r,q):
 v=spatial(*c[[0,2,1]],ang,slant,r,squeeze=7.2)
 K=[]
 for s in v.values():
  for what in ['wheel','axle','outer_brg']:
   a=s[what]
   S=score(a,q)
   if S[0]<2. or not ring_clear(a):return None
   K.append(a)
 return v,K
def find_candidates(q,r,pts,hole):
 for i in range(0,len(pts),7):
  c=pts[i].copy()
  if c[0]<=1e-4:angle=90.
  else:_,angle=xyz(r,c[0])
  # Acknowledge tilted stations if rotation around elbow gives enough leverage.
  aa=(60.,64.,68.,73.) if angle==0. else (57.,61.,65.,70.,75.,80.,87.,90.)
  for a in aa:
   Q=make_station(c,angle,a,r,q)
   if Q is None:continue
   v,hw=Q
   g=cov(r,pts,v,hole)
   j=np.nonzero(g>=1.5)[0]
   if not len(j) or j[-1]-j[0]+1!=len(j):continue
   yield (i,c,angle,a,(j[0],j[-1]),hw)
def clash(a,b):
 for ai,ab in a:
  for bi,bb in b:
   if sep(ab,bb)<1.5 and gap(ai,bi)<1.5:return True
 return False
def search(rows,maxp):
 rows=sorted(rows,key=lambda v:v[0]);N=len(rows);prev=np.full(N,-2);cost=np.full(N,1e6)
 for i,a in enumerate(rows):
  g=a[4]
  if g[0]==0:prev[i]=-1;cost[i]=1
  for j,b in enumerate(rows[:i]):
   if cost[j]+1>=cost[i] or b[4][1]<g[0] or b[4][1]>=g[1]:continue
   if clash(a[-1],b[-1]):continue
   ll=prev[j]
   if ll>=0 and clash(a[-1],rows[ll][-1]):continue
   cost[i]=cost[j]+1;prev[i]=j
 found=np.where(cost<1e5)[0]
 if not len(found):return None,[]
 k=max(found,key=lambda i:(rows[i][4][1],-cost[i]));end=int(rows[k][4][1]);out=[]
 while k>=0:
  i,c,p,t,two,_=rows[k];out.append([i,c.tolist(),p,t,two]);k=prev[k]
 return end,out[::-1]
def run():
 v=base();out={}
 for size,r in RADII.items():
  q=setup_case(v,size,r)
  pts=route(r);hole=.442 if size=='Pollen' else .713
  ds=test_ball(pts,r,q)
  print('ball obstacles',size,len(ds),ds[:10],flush=True)
  rows=list(find_candidates(q,r,pts,hole))
  end,Q=search(rows,len(pts)-1)
  runs=[]
  for i,c,a,t,(lo,hi),hw in rows:runs.append((i,c.tolist(),a,t,int(lo),int(hi)))
  print(size,'candidate count',len(rows),'end',end,'length',len(pts),'route',Q,flush=True)
  out[size]=dict(path=pts.tolist(),candidate_count=len(rows),rows=runs,ball_trouble=ds,connected=Q,end=end,
   exact_fixture='K04B T10 + Y06 as Astra restored; sampled pitch -20 and yaw0, no hood contact claimed',
   unchecked='slot motor/gear/belt, fixed to rotating interface geometry, paired-support CAD, P17/L2 connection, flexible drive')
 report(str(D/'route29.json'),out)
if __name__=='__main__':run()
