"""Conservative drive installation screen before the upper platform. No actuator wires, no torque assumption."""
from fast06 import *
from functools import lru_cache
def inspect():
 d=scene("y06");k=scene("k03")
 D={n:v for n,v in d.items() if n.startswith("Y") and not n.startswith(("Yaw","YBar","YAttach"))}
 d.update({n:v for n,v in k.items()if n=='Inner_L'})
 D["YawPin"]=d["YawPin"]
 S={n:v for n,v in d.items() if (n not in D and n not in ("YawBase","Deck")and not n.startswith(("YBar","YAttach","YawBolt","GR","GLF")))}
 @lru_cache(maxsize=16)
 def obj(n):return solid(d[n])
 def measure(x,y):
  return fcl.distance(x,y,fcl.DistanceRequest(),fcl.DistanceResult())
 u=np.array((-cos(radians(17*360/140)),sin(radians(17*360/140)),0))
 A=lambda v:np.array(v['bounds'])
 def gap(a,b):return np.linalg.norm(np.maximum(0,np.maximum(a[0]-b[1],b[0]-a[1])))
 close=[];skip=[];zclear=[];seats=[]
 for n,v in D.items():
  a=A(v)
  for n1,v1 in S.items():
   if n1=='YawGear' and n=='YawPin':continue
   B=A(v1)
   # test moving cassette at r=0…4.5, step .5 mm
   swept=np.array([a[0]+np.minimum(0.,4.5*u),a[1]+np.maximum(0.,4.5*u)])
   if gap(swept,B)>=4.:continue
   M=v['obj'][2]
   ck=solid(v)
   minv=1e4;where=None
   for x in np.arange(0.,4.55,.5):
    ck.setTransform(fcl.Transform(M[:3,:3],M[:3,3]+x*u))
    val=measure(ck,obj(n1))
    if val<minv:minv=val;where=x
   if minv<5.:close.append([round(minv,4),n,n1,where])
  if n=='YBridge':continue # bare foot on deck, inspect separately
  if a[0,2]>=112.:continue
  M=v['obj'][2]
  ck=solid(v);p0=[]
  for x in np.arange(0.,4.55,.5):
   ck.setTransform(fcl.Transform(M[:3,:3],M[:3,3]+x*u))
   p0.append(measure(ck,obj('YawBase')))
  seats.append([round(min(p0),4),n,int(np.argmin(p0))*.5])
 print('lateral',sorted(close)[:10],flush=True);print('plate',sorted(seats)[:10],flush=True)
 # Vertical drop at +4.5 mm: conservatively check every part which descends into the plate against the plate lower surface
 for n,v in D.items():
  a=A(v);M=v['obj'][2]
  if a[0,2]>=108.01 or n=='YBridge':continue
  ck=solid(v)
  ds=[]
  for h in np.arange(0.,108.-a[0,2]+.51,.5):
   ck.setTransform(fcl.Transform(M[:3,:3],M[:3,3]+4.5*u+[0,0,h]))
   ds.append(measure(ck,obj('YawBase')))
  zclear.append([round(min(ds),4),n,int(np.argmin(ds))*.5])
 print('vertical',sorted(zclear),flush=True)
 # Inner top bolt options for installing directly onto fully assembled plate and gear, upper deck removed
 drv=[]
 for x in (-45,60):
  for y in (92,100,108,116,124):
   p=np.array([x,y,110.2]);c=fcl.CollisionObject(fcl.Cylinder(3.85,105.),fcl.Transform(np.eye(3),p+[0.,0.,52.5]))
   vals=[]
   for n,v in d.items():
    if n.startswith(('G','Deck','YawBolt')):continue
    if gap([p-3.85,p+[3.85,3.85,105]],A(v))>5:continue
    vals.append((round(measure(c,obj(n)),4),n))
   drv.append([x,y,sorted(vals)[:2]])
 print('driver',drv,flush=True)
 Path('assembly06.json').write_text(json.dumps(dict(translate=sorted(close),plate=sorted(seats),vertical=sorted(zclear),tools=drv),indent=1))
if __name__=='__main__':inspect()
