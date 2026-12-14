"""Alternate stages in 2 axial lanes; 180-5M-09 with three 16T pulleys, all normal tooth-side wraps."""
from gear_flat34 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base());out={}
R=16*5/(2*math.pi)
h=math.sqrt(((180-80-34)/2)**2-17**2)
def shape_hull(A,D,B,x,sgn):
 # Swept envelope conservatively assumes belt fills whole projected triangle polygon for ball proximity.
 # FCL screen below uses the three explicit cylinder envelopes plus all three padded tangents.
 centers=np.array([B+[x,0,0], B+[x+34,0,0], B+[x+17,0,0]+sgn*h*D])
 gg=[(f'flange{i}',cyl(p,A,13.979069,12))for i,p in enumerate(centers)]
 for i,j in ((0,1),(1,2),(2,0)):
  tg=centers[j]-centers[i]; L=np.linalg.norm(tg);t=tg/L;k=np.cross(A,t)
  p=(centers[i]+centers[j])/2
  # Pick external tangent, not the inward tangent.
  if np.dot(k,centers[3-i-j]-p)>0:k=-k
  p+=R*k
  mat=np.column_stack((t,np.cross(A,t),A));sz=np.array([L,3.4,9.])
  b=np.abs(mat)@sz/2
  gg.append((f'span{i}{j}',(fcl.CollisionObject(fcl.Box(*sz),fcl.Transform(mat,p)),np.array([p-b,p+b]))))
 return gg
for mode,r in RADII.items():
 fixtures=atlas({n:g for n,g in scene(v,mode).items() if n.startswith(('K/','Y/','P/'))},[17,-131,-15],[277,131,160])
 out[mode]={}
 for s in (-1,1):
  for k,x in enumerate((42.,76.,110.,144.,178.,212.)):
   z=[]
   for sg,land in itertools.product((-1,1),(29.,31.,33.,36.,41.,44.)):
    A=s*M;D=s*N;B=np.array([0,0,r+7])+(r+16-7.2)*D+land*A
    g=shape_hull(A,D,B,x,sg)
    w=min((score(v,fixtures),i)for i,v in g)
    # Segment bound for the full moving P or N ball. Axles not part of this witness.
    ball0=(r+16-7.2) if sg==1 else (r+16-7.2-h)
    near=math.hypot(max(0,ball0-(R+1.7)),land-4.5)-r
    if w[0][0]>=2 and near>=2:z.append([sg,land,w,near])
   out[mode][f'{s}/{x}']=z
   print(mode,s,x,[(a,b) for a,b,_,_ in z],flush=True)
shared={k:sorted(set((a,b)for a,b,*_ in out['Pollen'][k])&set((a,b)for a,b,*_ in out['Nectar'][k]))for k in out['Pollen']}
best=[]
for l1,l2 in itertools.product((29.,31.,33.,36.,41.,44.),repeat=2):
 if abs(l1-l2)<12.75:continue
 if all(any(p==(l1 if j%2==0 else l2)for _,p in shared[f'{s}/{x}'])for s in (-1,1)for j,x in enumerate((42.,76.,110.,144.,178.,212.))):
  best.append([l1,l2])
print('shared',shared,'two whole lanes',best)
(U/'belt_d37.json').write_text(json.dumps(dict(h_mm=h,per_loop_wrap=[round(180-math.degrees(math.acos(17/33)),4)]*2+[round(2*math.degrees(math.acos(17/33)),4)],cases=out,shared=shared,whole_pairs=best,warning='Frame, ball, and gross shaft-plane offset only; not full circular belt wraps, bearings, lanes between elbow, stock or tension on exact robot.'),indent=2))
