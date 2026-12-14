"""I36: combined I35 rigid-ball departure, HOLD."""
from integrated35 import *
def pool(d,lo,hi,r):
 parts={}
 for k,v in d.items():
  a,z=rig.bound(v)
  if np.linalg.norm(np.maximum(0.,np.maximum(a-hi,lo-z)))<=r+5:parts[k]=v
 return BallSet(parts) if parts else None
def run():
 mbase.square=lambda: b.import_step(str(mbase.STOCK_DIR/(mbase.STOCK+'.step')))
 j=A.Joined();guide=b.import_brep(str(HERE/'I34-guide-sweep-HOLD.brep'))
 fw={n:w for v in library(j).values()for n,w in v.items()}
 results=[]
 for mode,r in rig.RADII.items():
  t=next(v for v in PREV[mode]['trials']if v['receiver_z']==216.)
  rise=t['stroke'];dx,_=phase(rise);length=t['required_lateral_mm']
  carry=packed_ram(carrier08(rise),'I36carrier');chain=packed_ram(move_chain(rise),'I36chain')
  f=world(j,mode,-20.,0.)
  ykeys={k for k,w in f.items()if k.startswith('Y/') and w['unit']in ('tower','yawpin','follower')}
  roi=(np.array([-length-2,-length-2,210.]),np.array([length+2,length+2,240.]),r)
  bed=pool({**fw,**chain,**{n:v for n,v in carry.items()if v['unit']!='fork'},**{n:v for n,v in f.items()if n not in ykeys}},*roi)
  fork=pool({n:v for n,v in carry.items()if v['unit']=='fork'},*roi)
  dests=[pool({n:q for n,q in world(j,mode,-20.,a).items() if n in ykeys},*roi) for a in np.arange(-145.,145.001,2.5)]
  for pitch in (-20.,0.,20.):
   u=upper(j,mode,pitch,0.,guide)
   wheels={n:v for n,v in u.items() if 'Rhino' in n or n.endswith('/Gecko32')}
   assert len(wheels)==4,(mode,list(wheels))
   hard=pool({n:v for n,v in u.items()if n not in wheels},np.array([-2.,-2.,210.]),np.array([length+2,2.,240.]),r)
   ats={n:BallSet({n:q})for n,q in wheels.items()}
   flags={};counts=dict(centers=0,hard_flags=0,fork_flags_after_start=0,narrow_hard=0)
   worst={}
   for yaw,dest in zip(np.arange(-145.,145.001,2.5),dests):
    rot=Z(yaw)[:3,:3]
    for off in (-1.,0.,1.):
     c=rot.T@np.array([dx,off,low(0.,off,r)+rise])
     mx=np.linspace(0.,length,int(np.ceil(length/.3))+1)
     for i,x in enumerate(mx):
      pl=c+np.array([x,0.,x*np.tan(np.deg2rad(35.))]);p=rot@pl
      checks={'fixed_lower':bed.gap(p,r),'upper_hard':hard.gap(pl,r)}
      if dest:checks['yaw_parts']=dest.gap(p,r)
      counts['centers']+=1
      counts['hard_flags']+=int(any(z[0]<-.05 for z in checks.values()))
      counts['narrow_hard']+=sum(z[-1]for z in checks.values())
      for k,z in checks.items():
       if z[0]<-.05:flags[z[1]]=flags.get(z[1],0)+1
      checks['paddle_intended_at_start']=fork.gap(p,r)
      counts['fork_flags_after_start']+=int(i>0 and checks['paddle_intended_at_start'][0]<-.05)
      for k,(mm,n,near,ct) in checks.items():
       if k not in worst or mm<worst[k]['gap']:worst[k]=dict(gap=mm,part=n,yaw=yaw,lateral=off,travel=x,point=p)
      if i==len(mx)-1:
       for k,g in ats.items():
        mm=g.gap(pl,r)[0]
        if k not in worst or mm>worst[k]['gap']:worst[k]=dict(gap=mm,part=k,yaw=yaw,lateral=off,travel=x,point=p)
   rec=dict(mode=mode,pitch=pitch,upper=len(u),upper_hard_in_roi=len(hard.n),lower_hard_in_roi=len(bed.n),yawing_parts_in_scene=len(ykeys),worst=worst,flag_parts=flags,**counts)
   results.append(rec)
   print(mode,pitch,counts,[(k,t['gap'],t['part'])for k,t in worst.items()],flags,flush=True)
   report(OUT/'I36-coupled-ball.json',dict(scope='Prescribed top departure with the I35 current scene, no powered feeding. ROI excluded distant parts; fork start and tire contact reported separately. HOLD.',results=results))
if __name__=='__main__':run()
