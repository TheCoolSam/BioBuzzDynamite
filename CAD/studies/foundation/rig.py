"""Joined geometry. K04B/T10, actual Y06 gear pair, Y08 sensor, H12B, J211-C.
All units mm or degrees. +X forward, +Y left, right-handed. All flags prototype analysis only.
"""
from cadbank import *
import fcl
from scipy.spatial import ConvexHull
from math import sin,cos,radians,degrees,sqrt,acos,hypot,asin,pi
RADII={'Pollen':35.56,'Nectar':45.974}
SLIDE={'Pollen':0.,'Nectar':21.697676807541384}
INTAKE0=degrees(asin(-46.88/82.5));INTAKEN=degrees(asin(-26.052/82.5))
AX=np.array([211.,0.,136.])
def bank(a):
 return AX+82.5*np.array([cos(radians(a)),0.,sin(radians(a))])
def hoodmotions(H,s,p):
 # Inherits the H12 compression eccentric AND the pitch arm transfer.
 m0=mat(H['Yoke']['alt']['Pollen']);ctr=np.linalg.solve(m0,mat(H['Horn']['alt']['Pollen'])[:,3])[:3];pivot=m0[:3,3]
 A=about(pivot,Yrot(p));front=about(pivot+[71.75,0,0],Yrot(-p*60/22))
 R=m0[:3,:3];x=18.75;x2=x-s
 angle=lambda z:degrees(acos(z/24))
 h=lambda z:sqrt(24**2-z**2)
 return {'slide':A@T(*(-R[:,0]*s)),'fixed':A,'arm':A@m0@about(ctr,Yrot(angle(x)-angle(x2)))@np.linalg.inv(m0),'follower':A@T(*(-R[:,0]*s+R[:,2]*(h(x2)-h(x)))),'pinion':front,'sector':A}
def base():
 return {k:readgroup(k)for k in 'KYPH'}
def placed(g,t):return {**g,'T':mat(t)}
def scene(v,size='Pollen',pitch=-20.,yaw=0.,arm=None,slide=None,lift=0.):
 out={}
 if arm is None:arm=INTAKE0 if size=='Pollen' else INTAKEN
 if slide is None:slide=SLIDE[size]
 sr=about(AX,Yrot(INTAKE0-arm));shift=T(*(bank(arm)-bank(INTAKE0)))
 h=hoodmotions(v['H'],slide,pitch)
 liftT=T(0,0,lift);yawT=Z(yaw)
 yr={'yawpin':about(mat(v['Y']['YawPin']['T'])[:3,3],Z(-yaw*140./26.)),'tower':yawT,
     'follower':about(mat(v['Y']['Encoder_Rotor']['T'])[:3,3],Z(-yaw*140./32.))}
 for tag,group in v.items():
  for n,g in group.items():
   u=g['unit'];m=mat(g['T'])
   if tag=='H':m=liftT@yawT@h.get(u,mat())@mat(g['alt']['Pollen'])
   if tag=='Y':m=liftT@yr.get(u,mat())@m
   if tag=='P':
    if u=='swing':m=sr@m
    if u=='bank':m=shift@m
   out[tag+'/'+n]=placed(g,m)
 return out
@functools.lru_cache(maxsize=350)
def hull(k):
 v,_=verts(k)
 try:return v[ConvexHull(v).vertices]
 except Exception:return v
def bound(item):return bb(points(hull(item['key']),item['T']))
def coords(d):return {n:bound(s)for n,s in d.items()}
def size_report(d,exact=False):
 B=coords(d)
 def limits():
  return [(float(B[n][i,j]),n)for i in range(2)for j in range(3)for n in [(min if i==0 else max)(B,key=lambda n:B[n][i,j])]]
 if exact:
  e=ext(list(B.values()))
  for n,g in d.items():
   if (B[n][0]<e[0]+.45).any()or(B[n][1]>e[1]-.45).any():B[n]=box(mv(restore(g['key']),g['T']))
 L=limits()
 bounds=np.array([a[0]for a in L]).reshape(2,3);size=bounds[1]-np.minimum(0.,bounds[0])
 return dict(entries=len(d),minmax=bounds,limit_parts=[a[1] for a in L],size=size,start_spare=457.2-size)
def sep(a,b):return np.linalg.norm(np.maximum(0.,np.maximum(a[0]-b[1],b[0]-a[1])))
def Ftr(t):
 m=mat(t);return fcl.Transform(np.ascontiguousarray(m[:3,:3]),np.ascontiguousarray(m[:3,3]))
@functools.lru_cache(maxsize=150)
def geom(k):
 v,f=verts(k)
 o=fcl.BVHModel();o.beginModel(len(f),len(v));o.addSubModel(v.astype(float),f);o.endModel()
 return o
def obj(g):return fcl.CollisionObject(geom(g['key']),Ftr(g['T']))
def gap(a,b):
 if fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult()):return -1.
 return fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
def pairs(a,b,tol=.2,same=False,skip=lambda n,k:False):
 ba,br=coords(a),coords(b);B=np.stack(list(br.values()));keys=list(br)
 cache={}
 for i,(n,g) in enumerate(a.items()):
  z=ba[n]
  idx=np.where(((B[:,0]<=z[1]+tol)&(B[:,1]>=z[0]-tol)).all(1))[0]
  for j in idx:
   if same and j<=i:continue
   k=keys[j]
   if skip(n,k)or sep(z,br[k])>tol:continue
   if n not in cache:cache[n]=obj(g)
   if k not in cache:cache[k]=obj(b[k])
   d=gap(cache[n],cache[k])
   if d<tol:yield (n,k,d)
def initial():
 v=base();start=scene(v)
 print('shape count',len(start))
 rec={}
 for case,kwargs in [('Pollen down',{}),('Nectar down',dict(size='Nectar')),('up',dict(arm=0.)),('Pollen neutral',dict(pitch=0.)),('Nectar neutral',dict(size='Nectar',pitch=0.))]:
  d=scene(v,**kwargs)
  r=size_report(d,case=='Pollen down'); print(case,r,flush=True);rec[case]=r
 for code,size,pitch in [('M','Pollen',-20),('Pollen','Pollen',0),('Nectar','Nectar',0)]:
  d=scene(v,size,pitch)
  assert max(abs(d['H/'+n]['T']-np.array(q['alt'][code])).max()for n,q in v['H'].items())<1e-6
  if code!='M':assert max(abs(d['P/'+n]['T']-mat(q['alt'][code])).max()for n,q in v['P'].items())<1e-6
 for tag in ('PK','PY','PH','HK','YK','HY'):
  a,b=[{n:t for n,t in start.items()if n.startswith(k+'/')}for k in tag]
  r=list(pairs(a,b,1.8))
  print(tag,len(r),[q for q in r if q[2]<0][:15],flush=True);rec[tag]=r
 report('baseline.json',rec)
if __name__=='__main__':initial()
