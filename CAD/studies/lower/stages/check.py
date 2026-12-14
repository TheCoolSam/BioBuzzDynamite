from gear_flat34 import *
from pathlib import Path
U=Path(__file__).parent
Q=updated(base())
cases={}
# A and B are complete rigid gear-bank rails, move along one common vector each.
def bar(c, size):
 m=np.column_stack(([1.,0.,0.],N,-M))
 b=np.asarray(size)/2.
 d=np.abs(m)@b
 return fcl.CollisionObject(fcl.Box(*size),fcl.Transform(m,np.asarray(c))),np.asarray(c)+np.array([-1,1])[:,None]*d
for mm in np.linspace(0.,1.,11):
 r=(1-mm)*RADII['Pollen']+mm*RADII['Nectar']
 # Use both real frozen intake poses; intermediate intake pose not alleged.
 fs=[]
 for tag in RADII:
  ss=scene(Q,tag)
  fs.append(atlas({n:g for n,g in ss.items() if n.startswith(('K/','Y/','P/'))},[-1,-121,-3],[267,121,150]))
 result={}
 for a,branch,offset,side in itertools.product([29.,32.,35.,38.,41.,44.],[-1,1],[0.,2.],[-1,1]):
  ax=side*M
  # axis along bank shaft; transverse normal is N
  p=np.array([144.,0.,r+7])+side*((r+16.-7.2)*N+a*M)
  # One high stiffness locating rail behind the spur row and bearing counterseat, not an OEM extrusion.
  core=bar(p+ax*8,+np.array([222.,(22.+offset),4.]))
  outer=bar(p+ax*(-9),np.array([222.,22.+offset,4.]))
  gl=[]
  for x in SC:
   v=p+[x-144.,0,0]
   gl.append((f'drive {x}',cyl(v,ax,10.8,13.)))
   gl.append((f'continuous stud {x}',cyl(v-16*ax,ax,4.66,48.)))
  for x,y in zip(SC,SC[1:]):
   v=p+[.5*(x+y)-144.,0,0]+branch*side*OP*N
   gl.append((f'idler {0.5*(x+y)}',cyl(v,ax,9.2,13.)))
  gl+=[('inner rail',outer),('outer rail',core)]
  q=[]
  for nm,g in gl:
   for tag,f in zip(RADII,fs):
    s=score(g,f)
    q.append((s[0],nm,tag,s[1]))
  result[f'{a},{branch},{offset},{side}']=min(q)
 cases[str(round(mm,2))]=result
 print(mm,flush=True)
w={k:min((a[k][0],b,*a[k][1:]) for b,a in cases.items()) for k in result}
keep={k:v for k,v in w.items() if v[0]>=2}
print('surviving banks', keep)
(U/'screen.json').write_text(json.dumps(dict(worst=w,passing=keep,samples=cases),indent=2))
