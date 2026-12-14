from gear_flat34 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base());out={}
h=8.849232208738771;R=16*5/(2*math.pi);I=5.5
th=math.atan2(h,17)-math.asin((R+I)/math.hypot(17,h))
def line_polyline():
 # From left driver around right: lower return traverses from right to left.
 d=np.arange(42.,246.1,34.);xs=[];ys=[]
 def arc(x,y,r,a,b):
  for t in np.linspace(a,b,int(abs(a-b)/.03)+2):
   xs.append(x+r*np.cos(t));ys.append(y+r*np.sin(t))
 for i,x in enumerate(d):
  a=(-math.pi/2 if i==0 else math.pi/2-th)
  z=(math.pi/2+th-2*math.pi if i==0 else -math.pi/2 if i==len(d)-1 else math.pi/2+th)
  arc(x,0.,R,a,z)
  if i<len(d)-1:arc(x+17,h,I,-math.pi/2+th,-math.pi/2-th)
 xs.append(xs[0]);ys.append(ys[0])
 return np.column_stack([xs,ys])
P=line_polyline()
for mode,r in RADII.items():
 g=scene(v,mode);q=atlas({n:a for n,a in g.items() if n.startswith(('K/','Y/','P/'))},[13,-113,-4],[270,113,140])
 for s,ori,hax in itertools.product((-1,1),(-1,1),(29.,32.,35.)):
  A=s*M;D=s*ori*N
  B=np.array([0.,0,r+7])+s*(r+16-7.2)*N+hax*A
  result={};none=[]
  for x in np.arange(42.,246.1,34.):
   result[f'16T complete flange {x}']=score(cyl(B+[x,0,0],A,13.97907,12),q)
   if x<246:
    result[f'smooth idler body {x}']=score(cyl(B+[x+17,0,0]+h*D,A,5.3,8),q)
    result[f'idler shaft {x}']=score(cyl(B+[x+17,0,0]+h*D,A,2.5,24),q)
  ws=P[:,0,None]*np.array([1.,0.,0.])+P[:,1,None]*D+B
  # Whole pitch path. Thick local box oriented through one segment; 1.7 mm radial half-thickness is deliberately padded.
  for j in range(len(ws)-1):
   X=ws[j];Y=ws[j+1];L=np.linalg.norm(Y-X)
   if L<1e-8: continue
   t=(Y-X)/L;k=np.cross(A,t)
   F=np.column_stack((t,k,A));p=(X+Y)/2
   spec=np.array([L+.1,3.4,9.]);cut=np.abs(F)@spec/2
   E=fcl.CollisionObject(fcl.Box(*spec),fcl.Transform(F,p)),np.array([p-cut,p+cut])
   result[f'belt segment {j}']=score(E,q)
  nearest=min((a[0],k,a[1]) for k,a in result.items())
  # Conservative pad against a ball centered anywhere along the straight path; wrap at endpoints included.
  ball=np.min(np.linalg.norm(ws[:,1:]-[0,r+7],axis=1))-r-math.hypot(4.5,1.7)
  out[f'{mode}/{s}/{ori}/{hax}']=dict(frame=nearest,ball_mm=ball)
  print(mode,s,ori,hax,nearest,ball,flush=True)
(U/'belt_d36_fit.json').write_text(json.dumps(dict(cases=out,measured_OEM_flange_R=13.979069, belt_pitch_length_polyline=float(np.linalg.norm(np.diff(P,axis=0),axis=1).sum()),warning='Fits assessed against frozen chassis poses, not under load or intended mating teeth. Drive/return bend loaded testing and exact procurement not evaluated.'),indent=2))
