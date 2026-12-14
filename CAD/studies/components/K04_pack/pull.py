"""Independent guard removal and wheel slide. Millimeters, OEM triangles, no load or finger claim."""
from wheel_access import *
POSES='Stowed','Pollen','Nectar'
def guard_screws(s):return [n for n in e.keys('K')if n.startswith(('K_Rail'+s,'K_Tie'+s))and '_O'in n]
def slide(k,sign,amount,excluded):
 b=e.bounds(k).copy()
 b[int(sign>0),1]+=amount*sign
 out={}; count=0
 for pose in POSES:
  for o in e.keys('KYPH' if pose=='Stowed' else 'P'):
   if o==k or o in excluded:continue
   t=e.bounds(o,pose);count+=1
   if min(np.minimum(t[1],b[1])-np.maximum(t[0],b[0]))<.00001:continue
   ref=o+'@'+pose
   if o.startswith('K_Tie'):
    mc=t.mean(axis=0)[[0,2]];rc=float(np.max(np.linalg.norm(e.pts(o)[:,[0,2]]-mc,axis=1)))
    center=np.asarray([212.,48.15] if k.startswith('K_F')else[-92.,48.15])
    rw=float(np.max(np.linalg.norm(e.pts(k)[:,[0,2]]-center,axis=1)))
    gap=float(np.linalg.norm(mc-center)-rw-rc)
    out[ref]=dict(kind='independent radial bound',wheel_R=rw,post_R=rc,bound=gap)
    assert gap>1
   else:
    start=max(0.,min(t[:,1]*sign)-max(e.bounds(k)[:,1]*sign));finish=min(amount,max(t[:,1]*sign)-min(e.bounds(k)[:,1]*sign))
    if o.endswith(('hub','axle')):
     samp=sorted(set([.01,.04,.1,.2,.3,.5,.7,1.,1.25,1.5,1.9,2.,2.1,2.5,3.,4.,5.,6.,8.,9.,10.,12.,14.,min(16.25,finish),finish]))
     q=[(round(d,6),e.dist(rotated(k,T(y=d*sign)),e.item(o,pose)))for d in samp if d<=finish+.0001]
     out[ref]=dict(kind='sampled only: mating surfaces can meet',start=start,finish=finish,checks=q,minimum=min(x[1] for x in q))
    else:
     n=math.ceil(finish-start); ds=np.linspace(start,finish,n+1)
     q=[(d,e.dist(rotated(k,T(y=d*sign)),e.item(o,pose)))for d in ds]
     d,c=min(q,key=lambda w:w[1])
     out[ref]=dict(kind='mesh lower bound',start=start,finish=finish,samples=len(q),peak_shift=d,min_sep=c,bound=c-.5*(finish-start)/n-.00001)
     assert out[ref]['bound']>1
 print(k,'sweep',amount,count,[(n,round(q.get('bound',q.get('minimum')),4))for n,q in out.items()],flush=True)
 return dict(name=k,boxes=count,stroke=amount,delta=[0,amount*sign,0],removed=sorted(excluded),pairs=out)
def compute():
 overlay.combine(e);rows=[]
 for side,sign in [('L',1),('R',-1)]:
  arm='K_Guard_'+side;rem=guard_screws(side);assert len(rem)==12
  rows.append(slide(arm,sign,55,rem))
  for cr in ['F','R']:
   tire='K_'+cr+side+'_wheel'
   rows.append(slide(tire,sign,70,rem+[arm]+[tire+'bolt'+str(n)for n in range(4)]))
 Path('pull.json').write_text(json.dumps(dict(sweeps=rows),indent=1))
if __name__=='__main__':compute()
