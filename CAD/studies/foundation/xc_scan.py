"""X-axis paired receiver screens in yaw coordinates. Test one reusable, linked four-shaft cheek, and drive side offset.
"""
from rig import *
def cyl(x,y,z,r,w,axis=0):
 return fcl.CollisionObject(fcl.Cylinder(r,w),Ftr(T(x,y,z)@(Yrot(90) if axis==0 else (X(90) if axis==1 else mat()))))
def brick(x,y,z,w,l,h):return fcl.CollisionObject(fcl.Box(w,l,h),Ftr(T(x,y,z)))
def qa(x,y,z,r,w,axis=0):
 size=np.full(3,r);size[axis]=w/2
 return cyl(x,y,z,r,w,axis),np.array([x,y,z])+np.array([-1,1])[:,None]*size
def qb(x,y,z,w,l,h):return brick(x,y,z,w,l,h),np.array([x,y,z])+np.array([[-.5],[.5]])*np.array([w,l,h])
def upright(x=6,r=16.,sq=7.,z0=175.,step=34.,count=4,ball=35.56,side=1):
 y=side*(ball+r-sq)
 bank={}
 for i in range(count):
  z=z0+step*i
  bank['T'+str(i)]=qa(x,y,z,r,16.)
  bank['A'+str(i)]=qa(x+5.,y,z,4.66,48.)
  bank['G'+str(i)]=qa(x+20.5,y,z,11.,9.)
  if i:bank['I'+str(i)]=qa(x+20.5,y,z-step/2.,8.,9.)
 for k,d in [('fore',12.),('aft',-12.)]:
  bank[k]=qb(x+d,y,z0+.5*step*(count-1),6.,20.,step*(count-1)+20.)
 return bank
def atlas(v,sizes,angles,lims=((-37.,-97.,148.),(63.,97.,300.)),include_y=True):
 lo,hi=np.array(lims);cache=set();held={}
 for name,a in itertools.product(sizes,angles):
  ds=scene(v,name,a)
  for n,q in ds.items():
   if n[0]!='H' and not(n[0]=='Y' and include_y):continue
   if n[0]=='Y'and q['unit']!='tower':continue
   key=(n,tuple(q['T'][:3].round(6).ravel()),name)
   if key in cache:continue
   cache.add(key)
   B=bound(q)
   if np.any(B[0]>hi)or np.any(B[1]<lo):continue
   held.setdefault(name,[]).append((n,a,B,obj(q)))
 return held
import itertools
def pairs_list(dim,fixtures,tol=2):
 B=np.stack([s[2]for s in fixtures])
 for n,(g,q)in dim.items():
  for i in np.where(((B[:,0]<=q[1]+tol)&(B[:,1]>=q[0]-tol)).all(1))[0]:
   name,ang,b,ob=fixtures[i]
   x=gap(g,ob)
   if x<tol:yield n,name,ang,x
def screen():
 v=base();ages=atlas(v,list(RADII),range(-20,21,4))
 answers={}
 for x in [-4,0,4,8,12,16]:
  issues={}
  for name,ball in RADII.items():
   for s in [-1,1]:
    q=upright(x=x,ball=ball,side=s)
    for tag,n,a,d in pairs_list(q,ages[name]):
     l=issues.setdefault(n,{}).setdefault(tag,[]);l.append([name,a,d])
  answers[str(x)]=issues
  print(x,len(issues),{n:','.join(v.keys()) for n,v in issues.items()if not n.startswith(('H/Anchor','H/Embed','H/GuideFix','H/Fixed','H/Post','H/Cross','H/Bearing_','H/CapBolt'))},flush=True)
 report('xc_scan.json',answers)
if __name__=='__main__':screen()
