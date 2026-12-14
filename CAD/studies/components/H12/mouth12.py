"""Upper-only entry: kinematic gauge, not a feed actuator. Fixed to yaw deck; no imaginary lift or assumed traction."""
from mechanical12 import *
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'ragnar_shooter_dec12'/'C23'))
from geometry import work
XW=52.5;HOLD=165.;O=np.array([90.,248.]);SX=21.697676807541384
V,dx,func=work(96)
def path(d,p,s,wall=XW):
 r=d/2.;a=48.+r;b=12.+r
 t0=math.radians(25.5+p);z=math.sin(t0);x=math.cos(t0)
 ctr=(V+[dx+s,0])@np.array([[-x,z],[z,x]])+O
 hold=np.array([0.,HOLD]);h=wall-r
 rise=O[1]-math.sqrt(a*a-(O[0]-h)**2)
 meet=np.array([h,rise]);theta=math.atan2(rise-O[1],O[0]-h)
 br=np.arctan2(ctr[:,1]-O[1],O[0]-ctr[:,0]);rho=np.linalg.norm(ctr-O,axis=1);cc=(a*a+rho*rho-b*b)/(2*a*rho)
 edge=br-np.arccos(np.clip(cc,-1,1));last=br+np.arccos(np.clip(cc,-1,1));arc=bool(np.all(cc<=1.));first=min(edge) if np.any(cc<=1.)else None
 line=np.vstack([np.c_[np.linspace(0,h,39),np.full(39,HOLD)],np.c_[np.full(85,h),np.linspace(HOLD,rise,85)]])
 grid=np.linspace(theta,max(theta,last.max()),350)
 pts=O+np.c_[-a*np.cos(grid),a*np.sin(grid)]
 def sep(X):return np.linalg.norm(X[:,None,:]-ctr,axis=2).min(1)-b
 def rim(q):return (O+np.array([-a*math.cos(q),a*math.sin(q)])).tolist()
 e=sep(line)
 out=dict(ball=d,pitch=p,slide=s,hold=hold.tolist(),nose_center=ctr[0].tolist(),touch_center=meet.tolist(),nose_at_park=float(e[0]),nose_approach=float(e.min()),nose_at_touch=float(e[-1]),unsupported_before_first=float((first-theta)*a) if first is not None else None,idler_engage=rim(first)if first is not None else None,min_closed_gap=float(min(rho)-60.),free_spare=float(min(rho)-60.-d),all_idlers_contact=arc)
 if arc:
  out['interroll_void_mm']=(a*(edge[1:]-last[:-1])).tolist()
  grid2=np.linspace(br[0],br[-1],3501);q=O+np.c_[-a*np.cos(grid2),a*np.sin(grid2)]
  w=-sep(q);out['nominal_overlap_mm']=[float(w.min()),float(w.max())]
 return out,line,pts
def geometric():
 rec={}
 for d,s0 in ((71.12,0.),(91.948,SX),(91.44,float(func(91.44-4)-dx))):
  for p in(-20.,0.,20.):
   for s in (0.,s0,37.5,SX):
    x,l,h=path(d,p,s);rec[str((d,p,s))]=x
    if s==s0:print('matched',round(d,2),p,np.round([x['nose_at_park'],x['nose_approach'],x['unsupported_before_first'],*x.get('nominal_overlap_mm',[])],3))
 Path('mouth.json').write_text(json.dumps(rec,indent=1))
def truecheck():
 P0=fcl.CollisionObject(fcl.Sphere(.05));test=[]
 tip=fcl.CollisionObject(fcl.Box(3.,24.,207.4-155.43),fcl.Transform(np.array([54.,0.,(207.4+155.43)*.5])))
 for d,s0 in ((71.12,0.),(91.948,SX)):
  r=d/2; end=0.
  for p in(-20.,0.,20.):
   for s in (0.,SX,37.5):
    a,line,pts=path(d,p,s);M=setup(s,p)
    testx={'gauge':a,'sweep':{}}
    G={};B={};wall=[]
    for k,q in P.items():
     v=mesh(k,M[k]);lo,hi=bd=bb(v)
     if hi[0]<-90 or lo[0]>76 or hi[1]<-65 or lo[1]>65 or hi[2]<110 or lo[2]>396:continue
     if near(bd,np.array([[52.5,-12.,155.43],[55.5,12.,207.4]]))<25:
      g=obj(k,M[k]);wall.append((distance(g,tip),k))
     if k.startswith(('Sleeve_','Rhino_')):continue
     if q['unit'] in ('fixed','slide') and not delta(k) and not k.startswith(('Tie_','Post','Anchor','Bearing_','Roller_spacer')):continue
     G[k]=obj(k,M[k]);B[k]=bd
    testx['wall']=sorted(wall)[:4]
    for tag,X in [('stage',line[:1]),('approach',line[1:]),('arc',pts if s==s0 else np.zeros((0,2)))]:
     if len(X)==0:continue
     trial=[];C=np.hstack([np.c_[X[:,0],np.full(len(X),y),X[:,1]] for y in (-5.,0.,5.)]).reshape(-1,3)
     for k,g in G.items():
      u,v=B[k];lb=np.linalg.norm(np.maximum(np.maximum(u-C,C-v),0.),axis=1)-r
      if lb.min()>26.:continue
      top=50.;samp=None
      for t in lb.argsort():
       if lb[t]>top+.1:break
       P0.setTranslation(C[t]);dd=distance(P0,g)+.05-r
       if dd<top:top=dd;samp=C[t]
      if samp is not None:trial.append([round(top,5),k,samp.tolist()])
     testx['sweep'][tag]=sorted(trial)[:6]
    print('real',d,p,s,[(k,v[:1])for k,v in testx['sweep'].items()],testx['wall'][:1]);test.append(testx)
    Path('throat.json').write_text(json.dumps(test,indent=1))
if __name__=='__main__':
 geometric();truecheck()
