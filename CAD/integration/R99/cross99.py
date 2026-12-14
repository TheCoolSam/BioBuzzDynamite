"""R98. Report actual nearest pairs for two disjoint groups by branch-and-bound. Never return cutoff as clearance.
FCL triangles are derivative CAD. A gap=0 is reported with contact identity for exact follow-up, never a penetration estimate.
"""
from assembly98 import *
import gc,time,math
class Cloud:
 def __init__(self,d,pre=None):
  assert d
  self.items=d;self.names=list(d);self.b=np.array([rig.bound(q)for q in d.values()]) if pre is None else pre
  self.obj={}
 def get(self,i):
  if i not in self.obj:self.obj[i]=rig.obj(self.items[self.names[i]])
  return self.obj[i]
 def nearest(self,b,window=0.):
  # Bounding boxes of the CAD triangulation are conservative for those same triangles.
  a=self
  z=np.maximum(0,np.maximum(a.b[:,None,0]-b.b[None,:,1],b.b[None,:,0]-a.b[:,None,1]))
  lo=np.einsum('ijk,ijk->ij',z,z).ravel()
  cnt=0;best=math.inf;chosen=None;hits=[];near=[];m=len(b.names)
  k=np.argmin(lo);i,j=divmod(int(k),m)
  v=rig.gap(a.get(i),b.get(j));upper=max(0.,window,v)+.00001
  ids=np.flatnonzero(lo<=upper**2)
  for k0 in ids[np.argsort(lo[ids])]:
   if lo[k0]>(max(best,window)+1e-6)**2:break
   i,j=divmod(int(k0),m)
   d=max(0.,v if k0==k else rig.gap(a.get(i),b.get(j)))
   cnt+=1;pr=(a.names[i],b.names[j])
   if d<=1e-7:hits.append(pr)
   if d<best:chosen=pr;best=d
   if d<window:near.append([*pr,d])
  assert chosen and math.isfinite(best)
  return dict(pairs=len(lo),narrow=cnt,mm=best,at=chosen,hits=hits,near=near)
def oldcheck(a,tag,p):
 groups=a.group(tag,p,legacy=True)
 old=Cloud(groups['hood']);w=Cloud(groups['receiver']);l=Cloud(groups['land'])
 return dict(receiver=old.nearest(w),landing=old.nearest(Cloud({n:q for n,q in groups['land'].items()if n!='I/Deck'})),deck_including_mates=old.nearest(Cloud({'I/Deck':groups['land']['I/Deck']})))
def yawscan(a,tag,angles):
 groups=a.group(tag)
 f=Cloud(groups['fixed'])
 tower=groups['tower'];rx=groups['receiver'];land=groups['land']
 wire0=Cloud({n:q for n,q in groups['frame'].items() if n.startswith('K/Cable')})
 world=groups['frame'];frame=Cloud({n:q for n,q in world.items()if q['unit'] not in ('yawpin','follower')})
 tips={p:a.group(tag,p)['hood']for p in (-20.,0.,20.)}
 out={};always={}
 for p,hood in tips.items():
  # unchanged relative positions when the deck yaws
  entr=Cloud({**groups['receiver'],**{n:u for n,u in land.items()if n!='I/Deck'}})
  always[p]=dict(current_hood=Cloud(hood).nearest(entr,4.),old_H12=oldcheck(a,tag,p),
   current_hood_to_receiver=Cloud(hood).nearest(Cloud(groups['receiver']),4.),
   current_hood_to_deck_including_mates=Cloud(hood).nearest(Cloud({'I/Deck':land['I/Deck']})),
   receiver_to_rotating_parts=Cloud(groups['receiver']).nearest(Cloud({**tower,**land}),4.))
  print('R98 hood',tag,p,'old hits',[(x,len(u['hits']))for x,u in always[p]['old_H12'].items()],'current',always[p]['current_hood']['mm'],always[p]['current_hood']['at'],flush=True)
 for yaw in angles:
  y=Z(yaw);ps=Cloud(transform(rx,y));t=Cloud(transform({**tower,**land},y))
  d=scene({'Y':a.v['Y'],'H':a.v['H']},tag,yaw=yaw)
  gear=Cloud({n:q for n,q in d.items() if n.startswith('Y/')and q['unit'] in ('yawpin','follower')})
  checks={'fixed_to_yaw_driver_and_encoder':f.nearest(gear),'fixed_to_receiver':f.nearest(ps),'fixed_to_ring_and_landing':f.nearest(t),'frame_and_intake_to_receiver':frame.nearest(ps),'yaw_driver_and_encoder_to_receiver':gear.nearest(ps)}
  if yaw in (-145,-90,-45,0,45,90,145):
   checks['existing_battery_wire_to_receiver']=wire0.nearest(ps)
   for p,hood in tips.items():
    hh=Cloud(transform(hood,y))
    checks['fixed_to_hood_'+str(p)]=f.nearest(hh)
    wires=Cloud({n:q for n,q in hh.items.items()if 'lead'in n})
    checks['fixed_to_leads_'+str(p)]=f.nearest(wires)
  out[str(yaw)]=checks
  if (yaw%30==0 or abs(yaw)==145):
   print('sample',tag,yaw,[(n,round(v['mm'],3),v['at'])for n,v in list(checks.items())[:4]],flush=True)
 return dict(fixed_to_frame=f.nearest(frame),invariant=always,rows=out)
def stats(q):
 result={}
 for yaw,checks in q['rows'].items():
  for n,v in checks.items():
   r=result.setdefault(n,dict(n=0,hits=0,pairs=0,narrow=0,small=None))
   r['n']+=1;r['hits']+=len(v['hits']);r['pairs']+=v['pairs'];r['narrow']+=v['narrow']
   if r['small']is None or v['mm']<r['small'][0]:r['small']=[v['mm'],*v['at'],yaw]
 return result
def run():
 a=Joined()
 quick='--quick'in sys.argv
 angles=[-145,-90,-45,0,45,90,145] if quick else list(range(-145,146))
 for tag in ['Pollen','Nectar']:
  r=yawscan(a,tag,angles);r['stats']=stats(r)
  report(D/('yaw99_'+tag+('_7' if quick else '_291')+'.json'),r)
  print('summary',tag,r['stats']['fixed_to_receiver'],r['fixed_to_frame']['mm'],r['fixed_to_frame']['at'],flush=True)
  gc.collect()
if __name__=='__main__':run()
