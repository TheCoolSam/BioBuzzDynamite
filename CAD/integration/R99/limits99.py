"""R99. Check the physical Pollen-down start model. Report separate post-start dimensions.
Reuse congruent extremal solid placements only by proven key+direction and projected offset.
"""
from assembly98 import *
import gc,time,resource
def extrema(j,q):
 bb0=rig.coords(q);ext0=ext(list(bb0.values()));faces={}
 for side in range(2):
  for axis in range(3):
   n1=[n for n,b in bb0.items()if abs(b[side,axis]-ext0[side,axis])<.50]
   for n in n1:faces.setdefault(n,[]).append([side,axis])
 raw={};cache={};best={};count=0
 for n,f in faces.items():
  t=q[n];m=t['T'];k=t['key']
  if k not in cache:cache[k]=[]
  keep=None
  for r,bv in cache[k]:
   if np.max(abs(m[:3,:3]-r[:3,:3]))<1e-10:
    keep=bv+m[:3,3]-r[:3,3];break
  if keep is None:
   keep=box(j.solid(t));cache[k].append((m,keep));count+=1;gc.collect()
  delta=float(np.max(abs(keep-bb0[n])))
  raw[n]=dict(mesh=bb0[n],native=keep,for_axes=f)
  bb0[n]=keep
  print(n,'native',keep.round(7).tolist(),'max face delta',round(delta,5),'rss',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,flush=True)
 a=ext(list(bb0.values()));dims=a[1]-np.minimum(a[0],0)
 return dict(candidates=len(faces),computed=count,limit_parts=[n for n in raw if np.min(abs(raw[n]['native']-a))<.00001],extrema_mm=a,size_from_floor=dims,spare_mm=457.2-dims,details=raw)
def trace(j):
 d=j.scene();b=rig.size_report(d,False)
 assert len(d)==841
 info=dict(entries=len(d),nominal_start_mesh=b,physical_settings_mm_or_deg=dict(pitch=-20.,yaw=0.,arm=rig.INTAKE0,Pollen_down=True,guide_shift=0.,hood_shift=0.))
 post={}
 for tag in ['Pollen','Nectar']:
  pmin=500.; pmax=-500.;zmax=-500; rad=0.;peak=None; minxx=1e4
  for p in np.arange(-20.,20.001,1.):
   g=j.group(tag,p)
   for name in ['tower','hood','land','receiver']:
    for n,q in g[name].items():
     v=points(rig.hull(q['key']),q['T']);r=np.hypot(v[:,0],v[:,1]).max()
     if r>rad:rad=r;peak=[n,p]
     if v[:,2].max()>zmax:zmax=v[:,2].max();tip=[n,p]
  other=rig.size_report({**g['frame'],**g['fixed']},False)
  post[tag]=dict(max_rotating_radius=rad,radial_witness=peak,highest=zmax,high_witness=tip,stationary_envelope=other['minmax'],all_yaw_bound=[max(other['minmax'][1,i],rad)-min(other['minmax'][0,i],-rad)for i in range(2)]+[zmax])
 info['post_start_pitch_grid']=post
 info['travel']=dict(bank_P=rig.bank(rig.INTAKE0),bank_N=rig.bank(rig.INTAKEN),N_minus_P=rig.bank(rig.INTAKEN)-rig.bank(rig.INTAKE0),P_angle=rig.INTAKE0,N_angle=rig.INTAKEN)
 report(D/'post99.json',info)
 print('post',post,flush=True)
 info['native_limit_recheck']=extrema(j,d)
 report(D/'limits99.json',info)
 print('physical start',info['native_limit_recheck']['size_from_floor'],flush=True)
if __name__=='__main__':trace(Joined())
