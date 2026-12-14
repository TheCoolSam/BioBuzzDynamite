"""Independently stage K04B under actual exchange poses; ground value is a conservative assumed sensitivity, never a physical result."""
from pull import *
from scipy.spatial import ConvexHull
import stages,os
WORK=Path(__file__).resolve().parent
B=WORK/'K04B'
def combineB():
 overlay.combine(e)
 raw=json.loads((B/'patchB.json').read_text())
 mesh=dict(np.load(B/'patchB.npz',allow_pickle=False));old=e.lib['K']
 class Store:
  def __getitem__(self,n):return mesh[n]if n in mesh else old[n]
 e.lib['K']=Store();e.db['K'].update(raw);e.item.cache_clear()
def run():
 combineB();k04b=json.load(open(B/'K04B.json'))
 pre.DATA['tools']=k04b['tools']
 tools=stages.correct(pre.run());assert len(tools)==164
 failed={}
 for k,v in tools.items():
  v['stage']=stages.step(k,True)
  v['already_present']=[n for n in v['hit']if stages.step(n)<=v['stage']]
  if v['already_present']:failed[k]=v['already_present']
 print('lines',len(tools),'blocked when assembled',sum(bool(v['hit'])for v in tools.values()),'still blocked if staged',failed,flush=True)
 # Preserve all imported unaltered positions except the explicitly moved fasteners and isolated lower rails.
 moving=[f'K_{n}' for n in k04b['changed']if n.startswith('Rail')]
 assert len(moving)==20
 before=[]
 for side,s in [('L',1),('R',-1)]:
  for j,u in [(0,-27),(2,150)]:
   n=f'K_Rail{side}{j}'
   for front in ('I0','I1','O0','O1'):
    cap=n+'_'+front
    x,y,z=e.bounds(cap).mean(0)
    assert abs(abs(x-u)-8)<.0001 and abs(abs(z-28)-8)<.0001 and (x-u)*(z-28)<0
    assert ((round(float(x)),round(float(z)),4.4) in [tuple(t)for t in k04b['board']['Inner']])
    assert ((round(float(x)),round(float(z)),4.4) in [tuple(t)for t in k04b['board']['Guard']])
 assert len(moving)==20
 for i,f in enumerate(moving):
  lo,hi=e.bounds(f);all_d=[]
  for pose in POSES:
   for p in e.keys('KYPH' if pose=='Stowed' else 'P'):
    if p.startswith(('K_Inner','K_Guard'))or p.startswith(f[:8]):continue
    a,b=e.bounds(p,pose)
    if min(np.minimum(b,hi)-np.maximum(a,lo))< -5.:continue
    all_d.append([e.dist(e.item(f),e.item(p,pose)),p,pose])
  before.append([f,sorted(all_d)[:6]])
 print('smallest non-mate', sorted((v[0][0],f,v[0][1])for f,v in before if v)[:6],flush=True)
 # Sensitivity for rigid chassis over contiguous flat-floor contacts. Assume maximum per-axle compression, not measured loads or stress.
 # AABB tab is limited to wheelbase/track; per-corner total drop enters tilt terms once per overhang.
 rr={}
 for c in ['FL','FR','RL','RR']:
  pts=e.pts('K_'+c+'_wheel')
  xz=pts[:,[0,2]]-[212. if c[0]=='F'else-92.,48.15]
  hull=ConvexHull(xz);rmax=np.max(np.linalg.norm(xz,axis=1));rmin=min(-hull.equations[:,-1])
  rr[c]=[float(rmin),float(rmax)]
 phase=48.15-min(r[0]for r in rr.values())
 rows=[]
 for t in [0.,1.,2.,3.,4.]:
  deflection_and_phase=t+phase
  overhang_pitch=54./304.
  overhang_roll=(211.-146.)/(2*146.)
  rigid_drop=deflection_and_phase*(1.+overhang_pitch+overhang_roll)
  # Trial allowances: 0.5 edge/assembly tolerance; 1.0 local frame sag; 2.0 floor step atop loaded flat plane.
  rows.append(dict(assumed_tire_compression=t,phase=phase,max_rigid_loss=rigid_drop,
   K04B_edge=14-rigid_drop-0.5-1.0-2.0,lowered_outline=12-rigid_drop-0.5-1.0-2.0))
 print('floor',[(r['assumed_tire_compression'],round(r['K04B_edge'],2),round(r['lowered_outline'],2))for r in rows],flush=True)
 Path(B/'screenB.json').write_text(json.dumps(dict(changes=moving,near=before,tools=tools,conflicts=failed,floor_rows=rows,unloaded_wheel_projection=rr,assumption='Contact phase triangle-hull estimate. Deflection brackets, 0.5 fit, 1.0 sag and 2 mm local crest are what-if scenarios, not vendor measurements or dynamic proof. Requires loaded floor inspection.'),indent=1))
 assert not failed
 assert min(v[0][0]for f,v in before if v)>2
if __name__=='__main__':run()
