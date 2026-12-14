"""P11 sanity-check P4→R102→Rhino at real gap and size-specific stop heights.
Nominal cylinder/ring envelope contact witness only, not a powered handoff.
"""
import json,math
import numpy as np
from pathlib import Path
D=Path(__file__).parent
BALL=[('Pollen',35.56,47.5,218.06),('Nectar',45.974,55.,228.474)]
# Fixed paddle box witnesses from the P4 original printed source; top shelf and lips.
REAR=-39.5+8/(2*math.tan(math.pi/10))+32.
PADS=[[REAR-24.5,REAR+24.5,-29,29,1.5,6.5],
      [REAR+1-19,REAR+1+19,23,27,3.9,10.9],
      [REAR+1-19,REAR+1+19,-27,-23,3.9,10.9]]
def sample(radius,gap,cx,cz,axis,take,run):
 a=np.deg2rad(axis);t=np.deg2rad(run)
 travel=np.arange(0,39.,.25)
 x=travel*np.cos(t);z=take+travel*np.sin(t)
 rhino=radius+48-np.hypot(x-90,z-248)
 reached=np.flatnonzero(rhino>=2)
 if not len(reached):return None
 i=int(reached[0]);x=x[:i+1];z=z[:i+1];p=np.stack((x,z),axis=1)
 de=p-[cx,cz];length=np.abs(de@[-np.sin(a),np.cos(a)])
 radial=np.abs(de@[np.cos(a),np.sin(a)])
 # Vary lateral error in both directions; both opposed wheels must maintain contact.
 # Artificial radius loss and face error are placement allowances, not measured tire properties.
 loss=.8; face=7.7
 near=np.hypot(np.maximum(0,np.hypot(gap+1.,radial)-(16.-loss)),np.maximum(0,length-face))
 far=np.hypot(np.maximum(0,np.hypot(gap-1.,radial)-16.),np.maximum(0,length-8.))
 return dict(points=p,minimum_far_wheel_capture=float(np.min(radius-.4-near)),
             maximum_near_wheel_overlap=float(np.max(radius+.4-far)),required_lateral_mm=float(x[-1]),arrival_Z=float(z[-1]))
def side_sweep(radius,p,take):
 ys=np.deg2rad(np.arange(-145.,146.));x=p[:,0,None]*np.cos(ys);y=p[:,0,None]*np.sin(ys)
 z=np.repeat(p[:,1,None],len(ys),axis=1)
 centers=np.stack([x,y,z],axis=-1)
 stop=take-6.5-radius
 best=(1e9,None,None)
 for num,(a,b,c,d,e,f) in enumerate(PADS):
  lo=np.array([a,c,e+stop]);hi=np.array([b,d,f+stop])
  gap=np.linalg.norm(np.maximum(0,np.maximum(lo-centers,centers-hi)),axis=-1)-radius
  # The flat top may touch at the exact launch sample by construction, not an interference.
  location=np.unravel_index(np.argmin(gap),gap.shape)
  best=min(best,(float(gap[location]),int(location[0]),int(location[1])-145,num))
 return dict(paddle_ref_stop_Z=stop,minimum_signed_ball_to_pad_box_mm=best[0],sample=best[1],yaw=best[2],component=best[3])
def full(q,poses):
 rec=[]
 for (n,r,g,top), (take,ang) in zip(BALL,poses):
  if take>top: return None
  ret=sample(r,g+q[3],q[0],q[1],q[2],take,ang)
  if ret is None:return None
  pts=ret.pop('points')
  rec.append(dict(size=n,capture_Z=take,exit_angle=ang,**ret,support=side_sweep(r,pts,take)))
 return rec
def main():
 handoff0=(10.,217.,55.,0.)
 base=full(handoff0,[(214.,45.),(224.,45.)])
 results=[]
 for x in (6.,8.,10.,12.,14.):
  for z in (214.,216.,217.,218.,220.):
   for tilt in (45.,50.,55.,60.,65.):
    for g in (-1.,-.5,0.,.5,1.):
     q=(x,z,tilt,g)
     for a in (35.,40.,45.,50.,55.,60.):
      if abs(a-tilt)>12:continue
      pair=[]
      for mode,r,G,top in BALL:
       opts=[]
       for take in np.arange(top-6.,top-2.+.01,1.):
        ret=sample(r,G+g,x,z,tilt,float(take),a)
        if not ret or ret['maximum_near_wheel_overlap']>(7 if mode=='Pollen' else 10):continue
        opts.append((ret['minimum_far_wheel_capture'],take,a))
       if not opts:break
       pair.append(max(opts))
      if len(pair)<2:continue
      results.append((min(q0[0]for q0 in pair),q,pair))
 results.sort(reverse=True)
 good=dict(baseline=base,best_witnesses=[dict(score=v,receiver_XZ_tilt_shared_gap_delta=q,modes=full(q,[(a,b)for k,a,b in p])) for v,q,p in [max((r for r in results if r[1][2]==i)) for i in (45.,50.,55.,60.,65.)]],
     minimum_reserved_lift_stroke_mm=2.,shared_exit_angle_for_both_sizes=True,sampled_yaw_for_stated_pad_candidate=291,meaning='Ball and padded rigid wheel envelopes, fixed paddle on release; no modeled opposing hood capture or hardware routing. Pollen/Nectar top heights capped by actual P4 trajectory.')
 (D/'tilt_variants.json').write_text(json.dumps(good,indent=2)+'\n')
 print('base',base,'best',good['best_witnesses'][:1],flush=True)
if __name__=='__main__':main()
