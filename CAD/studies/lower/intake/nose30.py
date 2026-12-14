"""Fixed vertical last-stage belt return, dimensional witness only."""
from diagonal_feed import *
from route29 import cov,setup_case
D=Path(__file__).resolve().parent
upper={'Pollen':(152.04,158.60),'Nectar':(150.28,160.48)} # reference mouth28, not independently validated
rt=8.0
def assembly(r,sq=6.):
 stuff={}
 top=151.-rt
 for s in [-1.,1.]:
  a=r-sq+rt
  things={
   'vertical loop envelope':box([0,s*a,123],[9.5,16.,40.]),
   'idler flange':cyl((0,s*a,top),(1,0,0),7.547,12.),
   'through axle envelope':cyl((0,s*a,top),(1,0,0),3.05,23.),
  }
  for side in (-1,1):
   things['fork '+str(side)]=box([side*8.3,s*a,125.],[3.43,12.,46.])
  stuff.update({str(s)+' '+k:v for k,v in things.items()})
 return stuff
def report_size(v,size,r):
 prior=loadjson(D/'route29.json')[size]
 j,c,p,a,_=prior['connected'][-1]
 P=spatial(c[0],c[2],c[1],p,a,r,squeeze=7.2)
 ga=setup_case(v,size,r)
 ans=[]
 for sq in (5.5,6.0,6.5):
  stuff=assembly(r,sq)
  cl={k:score(o,ga) for k,o in stuff.items()}
  hist=[]
  # World all-yaw check for the fixed nose: below hard upper cap 151. Only the
  # lower wheel/axle supports are screened here, not the moving receiver or yaw.
  for n,g in P.items():
   for k,v in g.items():
    if k in ('at','axis'):continue
    for nn,(b,bb) in stuff.items():
     q=sep(v[1],bb)
     if q<3.:q=gap(v[0],b)
     hist.append((q,n,k,nn))
  z=np.arange(107.,162.01,.05)
  pts=np.column_stack([np.zeros(len(z)),np.zeros(len(z)),z])
  lower=cov(r,pts,P,.442 if size=='Pollen'else .713)
  # Finite return path: radial wrapped outer radius 8, lateral error 1.5, includes a .25mm stand-in belt tolerance.
  # Proper engagement requires positive contact on both moving sides and the true tooth backing, not an ideal arc.
  bmargin=r+rt-np.hypot(r-sq+1.5+rt,np.maximum(z-(151.-rt),0.))-.25
  a0=np.flatnonzero(np.minimum(lower,bmargin)>=1.5)
  a1=np.flatnonzero((bmargin>=1.5)&(z>=upper[size][0])&(z<=upper[size][1]))
  where=lambda a:z[a[[0,-1]]].round(3).tolist()if len(a) else None
  m=dict(sq=sq,min_static=min(cl.values()),cl=cl,neighbours=sorted(hist)[:12],
   gear_clear=lambda:None, max_r=max(float(np.max(np.linalg.norm(np.array(list(itertools.product(*vi[1][:,:2].T))),axis=1)))for vi in stuff.values()),
   handover_lower=where(a0),handover_upper_precedent=where(a1))
  del m['gear_clear']
  ans.append(m)
 return ans
def run():
 q=base();o={}
 for label,r in RADII.items():
  ans=report_size(q,label,r);print(label,[(m['sq'],m['min_static'],m['neighbours'][0],m['handover_lower'],m['handover_upper_precedent'])for m in ans],flush=True)
  o[label]=ans
 report(str(D/'nose30.json'),o)
if __name__=='__main__':run()
