"""A separate trial order for straight-line access. This is not a moving-subassembly proof."""
import pre, overlay
import numpy as np, math, json
from pathlib import Path
e=pre.e
def step(k,driver=False):
 x=k[2:]
 if k.startswith('H_'):return 95
 if k.startswith('P_'):return 90
 if k.startswith('Y_'):
  if x.startswith(('GL','GR')):
   if '_Top'in x:return 55
   return 20
  if x.startswith(('Ring','Deck','YawGear','YawPin','Outer','Inner','YawBolt')):return 72
  return 52
 if x.startswith('Inner'):return 20
 if x.startswith('Guard') or (x.startswith(('Tie','Rail'))and '_O'in x):return 80
 if x.startswith('CornerStud_') or x.startswith(('TieR1','TieL1')):return 48
 if x.startswith(('Rail','Tie')):return 20
 if x.startswith(('Pack','Strap','Cable')):return 98
 if x.startswith('Across') or x.startswith('Shoe'):return 45
 if x.startswith('REV_'):
  if x.endswith(('nut1','screw1')):return 60
  return 24
 if x[:2] in ('FL','FR','RL','RR'):
  n=x[3:]
  if n.startswith('motorbolt') and driver:return 10
  if n.startswith('motorbolt') or n in ('barrel','mount','output','pilot'):return 30
  if n in ('pinion','pilot_tube','pilot_shim'):return 30
  if n.startswith('mountbolt'):return 30
  if n.startswith('wheel') or n=='hub':return 75
  return 35
 raise ValueError(k)
def correct(res):
 for k,v in res.items():
  if k.startswith('K_REV_') and '_nut'in k:
   peer=k.replace('_nut','_screw')
   v['matched_screw']=peer
   v['hit']=[n for n in v['hit'] if n!=peer]
 return res
def dimensions(s):
 letter='L'if s==1 else'R'
 rod='K_CornerStud_'+letter
 parts=['K_Across0','K_Tie'+letter+'1',rod]
 threads=[]
 for j,k in enumerate(parts[:2]):
  p=e.pts(k)
  a=(132.-s*p[:,1]) if not j else (s*p[:,1]-135.43)
  r=np.hypot(p[:,0]+140,p[:,2]-20)
  slot=(r>=1.98)&(r<2.16)&(a<20.)&(a>=0.)
  depths=a[slot]
  first=float(depths.min()); last=float(depths.max())
  assert len(depths)>500
  width=max(np.diff(np.sort(depths)))
  # Observe turn depth; no thread-form fit or exact phase claim.
  threads.append(dict(name=k,first=first,last=last,max_gap=float(width),count=len(depths)))
 pts=e.pts(rod); arr=np.sort(np.abs(e.bounds(rod)[:,1]))
 assert np.max(abs(arr-[122.5,142.5]))<.001
 p=e.pts('K_Tie'+letter+'1')
 p2=p[:,[0,2]]-[-140.,20.]
 R=float(np.linalg.norm(p2,axis=1).max())
 flats=np.ptp(p2@np.stack([np.cos(np.arange(6)*np.pi/3+np.pi/6),np.sin(np.arange(6)*np.pi/3+np.pi/6)]),axis=0)
 assert max(np.abs(flats-7))<.0001
 wheel=e.pts('K_R'+letter+'_wheel')
 rw=float(np.hypot(wheel[:,0]+92,wheel[:,2]-48.15).max())
 clearance=math.hypot(48,28.15)-R-rw
 # Rear-entry holder: 22 across head x 8 thick. |Y|191..199. Sweep 0..60 degrees upward from rear-facing horizontal. Accessible as far as rear exterior.
 corner=[-140,20]
 swept_box=np.array([[-260.,191 if s==1 else -199.,4.],[ -124.,199. if s==1 else -191.,137.]])
 shortlisted=[k for k in e.keys('KYPH')if (np.minimum(e.bounds(k)[1],swept_box[1])>=np.maximum(e.bounds(k)[0],swept_box[0])).all()]
 assert set(shortlisted)<=set(['K_Tie'+letter+n for n in ('1','1_O','0','0_O')])
 others=[k for k in shortlisted if '0'in k]
 # Upper tie center (-139,90), clearance to tilted holding bar for all 0…60 degrees:
 tieaxis=1*math.sin(math.pi/3)+70*math.cos(math.pi/3)
 transverse=tieaxis-11-4
 swept_ground=20.-math.sqrt(2)*11.
 # At +60 deg the 100mm rear entry extends +86.6 above center, with head half width 11.
 return dict(side=letter,thread_mesh=threads,stud_end_abs_y=arr.tolist(),rail_depth=132.-arr[0],tie_depth=arr[1]-135.43,prior_tie_R=R,flat_widths=flats.tolist(),wheel_R=rw,wheel_to_post_radial=clearance,holder_slab_candidates=shortlisted,slab_to_wheel=191.-max(np.abs(wheel[:,1])),slab_to_guard=207.43-199.,to_upper_tie_min=transverse,to_ground_min=swept_ground)
def main():
 overlay.combine(e)
 pre.DATA['tools']=json.load(open('K04A.json'))['tools']
 tools=correct(pre.run());assert len(tools)==164
 out={}
 missed=[]
 for k,v in tools.items():
  v['stage']=step(k,True)
  v['already_present']=[x for x in v['hit'] if step(x)<=step(k,True)]
  if v['already_present']:missed.append((k,v['already_present']))
  for k2 in v['hit']:out.setdefault(k2,[]).append(k)
 print('positions',len(tools),'blocked_final',sum(bool(v['hit'])for v in tools.values()),'blocked_stages',missed,flush=True)
 print('limiting',[(k,len(v))for k,v in sorted(out.items(),key=lambda p:len(p[1]),reverse=True)[:15]],flush=True)
 dims=[dimensions(s)for s in [1,-1]]
 print(dims,flush=True)
 Path('assembly.json').write_text(json.dumps(dict(source=e.fingerprint(),tools=tools,global_conflicts=out,stage_conflicts=missed,dimensions=dims),indent=1))
if __name__=='__main__':main()
