"""J210A CAD witnesses: two direct plates and tools, in mm. Holds K03 drive geometry unchanged."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'ragnar_path_dec13/P10'))
from layout import *
base=Path(__file__).parent
X0=211.;Z0=136.;X1=231.;Z1=136+sqrt(82.5**2-20**2)
pins=((239.,96.5),(258.,96.5),(258.,80.5))
pieces={}
def emit(n,q):
 vs,fs=q.tessellate(.04,.25)
 pieces['v'+n]=np.array([tuple(p)for p in vs])
 pieces['f'+n]=np.array(fs,dtype=np.int32)
 print(n,round(q.volume,2),np.round(bounds(q),3).tolist(),flush=True)
# Stock nut's 0 plane faces the plate.
nut=b.import_step(str(base.parents[2]/'ragnar_inboard_drive/assets/2812-0004-0007.step'))
for s,k in ((1,'L'),(-1,'R')):
 pts=[(193,94),(227,74),(264,74),(264,107)]
 if s==1:pts +=[(256,162),(256,242),(204,242),(204,160),(193,149)]
 else:pts +=[(254,170),(192,170)]
 theta=math.asin((89.12-136.)/82.5)
 lowZ=136.-5.*math.tan(theta)-(19.5+3.992182293877361)/math.cos(theta)
 print("stop",lowZ)
 pl=trapezoid(pts,4,4).cut(cut(206.,lowZ),cut(244.,161.5),cut(X0,Z0,7.05),cut(X0-13,Z0),cut(X0+13,Z0),*[cut(x,z)for x,z in pins])
 if s==1:
  # Two identical 245 mm 5M loops at 82.5 mm. No moving centers.
  pl=pl.cut(cut(X1,Z1,19.45),*[cut(X1+i,Z1+j,2.2)for i in (-16,16)for j in (-16,16)])
 emit(k+'Foot',mv(pl,T(0,130*s-2,0)))
 for i,(x,z)in enumerate(pins):
  emit(k+'M4Nut'+str(i),mv(nut,T(x,128*s,z)*X(90*(s+1))))
  emit(k+'Bit'+str(i),cyl(x,139.43*s,z,3.85,110,(0,s,0)))
  emit(k+'Socket'+str(i),cyl(x,128*s,z,5.25,25,(0,-s,0)))
 for j in range(2):
  x,z=(X0,Z0) if j==0 else (0.,0.)
  R=5.4
  lead=3.0 if s==1 else 4.25
  emit(k+'Takeup'+str(j),ring(x,198*s,z,R,4.1,lead,(0,s,0)))
  if j==0:emit(k+'Inboard',ring(x,192*s,z,R,4.1,1,(0,s,0)))
  else:emit(k+'Gap',ring(0,116*s,0,R,4.1,26,(0,s,0)))
for n in (0,1,2):
 x,z=pins[n]
 emit('LBlockBit'+str(n),cyl(X1+(16 if n else -16),128,Z1+(-16 if n!=2 else 16),3.85,110,(0,-1,0)))
emit('LBlockBit3',cyl(X1-16,128,Z1+16,3.85,110,(0,-1,0)))
emit('CaseBelt',mv(belt(((X0,Z0),(X1,Z1))),T(0,150.5,0)))
# K03 drill locations. Only the RH impact panel requires belt clearance.
import json
p=json.loads((base.parents[2]/'ragnar_chassis_dec13/K03/dims.json').read_text())
pts=[(-146,14),(266,14),(266,71),(213,110),(168,110),(144,122),(-24,122),(-49,102),(-146,102)]
g=trapezoid(pts,3.43,4.).cut(*[cut(x,z,d/2.) for x,z,d in p['drills']['Guard']])
emit('Guard_R',mv(g,T(0,-210.86,0)))
# One bilateral arm profile, flat-cut. Rooted at local pivot. Hole bottoms −15 and +17.5, not a tapped fastener release.
arm=smoothbox(41.25,0,1.25,122.5,4,41.5,18)
for x in (0.,82.5):
 arm=arm.cut(cut(x,0,7.05),cut(x,-15),cut(x,17.5))
ret=smoothbox(0,0,1.25,18,1.50,40.5,4.).cut(cut(0,0,5.9),cut(0,-15),cut(0,17.5))
for k,s in (("L",1),("R",-1)):
 arm0=T(X0,0,Z0)*Y(-deg(theta))
 emit(k+"Arm",mv(arm,arm0*T(0,195*s,0)))
 emit(k+"Arm0Retain",mv(ret,arm0*T(0,198.8*s,0)))
 emit(k+"Arm1Retain",mv(ret,arm0*T(82.5,198.8*s,0)))
np.savez_compressed(base/'support_v3.npz',**pieces)
