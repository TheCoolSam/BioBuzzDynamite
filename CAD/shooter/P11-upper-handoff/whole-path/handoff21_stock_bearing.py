"""I16: actual raised-hood and receiver hard surfaces for the new lift heights. HOLD."""
from sync08 import *
from itertools import product
sys.path.insert(0,str(HERE/'reference/raised'))
import assembly98 as A
from guide17_relief import capsule
def scan():
 j=A.Joined()
 _,f0,s0,m0,l0=A.assemble(j.v,j.R,j.C,'Pollen',-20.)
 guide=b.import_step(str(HERE/'I17-guide-relief-HOLD.step'))
 assert len(guide.solids())==1
 stock_dir=Path(os.environ['RAGNAR_R103_DIR'])
 altered={}
 for side in (-1,1):
  n='H/Outlet_'+str(side)
  ref=b.import_brep(str(stock_dir/f'R103-rear-outlet-{side}-HOLD.brep'))
  # R103 saved at the exact Pollen -20 degree world pose. Restore each local master.
  master=mv(ref,np.linalg.inv(m0[n]['T']))
  # Further trim only the new Pollen departure near the previously patched -20 deg outlet.
  # A 1.9 mm over-radius encloses the represented lateral/polygon variation.
  p0=(0.,0.,214.51068833667563);p1=(12.492068675407126,0.,223.25772899102907)
  cutter=mv(capsule(p0,p1,35.56+1.9),np.linalg.inv(m0[n]['T']))
  changed=master.cut(cutter).clean()
  if not changed.is_valid or len(changed.solids())!=1:
   raise RuntimeError(('broken outlet',n))
  print('trim',n,master.volume,changed.volume,flush=True)
  altered[n]=changed
  if os.environ.get('EXPORT_I21')=='1':bd.export_brep(changed,str(HERE/f'I21-outlet-{side}-local-HOLD.brep'))

 bearing=float(sys.argv[-1])
 previous=loadjson(HERE/'evidence/upper_height_seed.json')
 out={}
 ray=np.array([-2**-.5,0.,2**-.5])
 for name,r in rig.RADII.items():
  v=next(t for t in previous[name]['trials']if t['receiver_z']==216.)
  drift,_=phase(v['stroke'])
  arms={}
  for side in (-1,1):
   c=np.array([10.,side*(46.5 if name=='Pollen' else 54.),216.])
   for k,s in [('core reserve',A.cylinder(c,ray,6.2,16.)),('shaft reserve',A.cylinder(c+ray*((bearing+8.5)/2.),ray,4.65,bearing-1.5)),('bearing reserve',A.cylinder(c+ray*bearing,ray,7.5,5.))]:
    add(arms,f'Handoff/{side}/{k}',s)
  stock=source('1611-0514-4008')
  origin=box(stock).mean(axis=0)
  for sg in (-1,1):
   c=np.array([10.,sg*(46.5 if name=='Pollen' else 54.),216.])
   key=f'Handoff/{sg}/bearing reserve'
   del arms[key]
   transform=mat(b.Plane(origin=tuple(c+ray*bearing),z_dir=tuple(ray)).location*b.Rot(90,0,0))@T(*(-origin))
   add(arms,f'Handoff/{sg}/1611 bearing',mv(stock,transform))
  recv=packed(arms,'I21'+str(bearing)+name)
  bins=[]
  for p in (-20.,-10.,0.,10.,20.):
   _,s,z,I,l=A.assemble(j.v,j.R,j.C,name,p)
   world={**s,**z,**I,**l,**recv}
   fix={}
   for n,g in altered.items():
    add(fix,n,mv(g,I[n]['T']))
   add(fix,'I/Guide',mv(guide,T(0.,28. if name=='Nectar' else 0.,0.)))
   world.update(packed(fix,'I19'+name+str(p)))

   # A yaw-local physical ball path spans ±1.65 mm at inlet. Keep all parts whose
   # exact local mesh box can approach the path within radius+6, including Rhino.
   patch={}
   for n,g in world.items():
    lo,hi=rig.bound(g)
    corner=np.maximum(0.,np.maximum(lo-np.array([15.,2.,236.]),np.array([-2.,-2.,212.])-hi))
    if np.linalg.norm(corner)<=r+6:patch[n]=g
   rh={n:g for n,g in patch.items()if g['sku'].startswith('3601-')or 'Rhino' in n}
   gg={n:g for n,g in patch.items()if n not in rh}
   print(name,p,len(world),len(patch),'Rhino',list(rh),flush=True)
   probes={'any_except_Rhino':BallSet(gg),'intended_Rhino':BallSet(rh)} if rh else {'any_except_Rhino':BallSet(gg)}
   diag='--isolate-guide' in sys.argv
   if diag and 'I/Guide' in gg:
    probes['guide_only']=BallSet({'I/Guide':gg['I/Guide']})
    probes['other_than_guide_and_Rhino']=BallSet({k:v for k,v in gg.items() if k!='I/Guide'})
   result={k:dict(n=0,pairs=0,negative=0,min=None,last_max=None)for k in probes}
   for y,az in product((-1.,0.,1.),np.arange(-145.,145.01,2.5)):
    h=low(0.,y,r)+v['stroke'];yaw=np.deg2rad(az)
    x0=drift*cos(yaw)+y*sin(yaw);y0=-drift*sin(yaw)+y*cos(yaw)
    for x in np.linspace(0.,v['required_lateral_mm'],int(np.ceil(v['required_lateral_mm']/.45))+1):
     xyz=np.array([x+x0,y0,h+x*np.tan(np.deg2rad(35.))])
     for k,g in probes.items():
      gap0,n,_,count=g.gap(xyz,r)
      row=result[k];row['n']+=1;row['pairs']+=count;row['negative']+=int(gap0<-.05)
      if row['min'] is None or gap0<row['min']['mm']:
       row['min']=dict(mm=gap0,part=n,yaw=az,drift_y=y,xyz=xyz)
      if x>=v['required_lateral_mm'] and (row['last_max']is None or gap0>row['last_max']['mm']):
       row['last_max']=dict(mm=gap0,part=n,yaw=az,drift_y=y,xyz=xyz)
   print(name,p,[(k,a['min'],a['negative'])for k,a in result.items()],flush=True)
   bins.append(dict(pitch=p,total_hood_parts=len(world),near_classes=list(patch),ref_rhino=list(rh),results=result))
   out[name]=bins
   report(HERE/f'evidence/handoff21-{bearing:g}.json',dict(modes=out,scope='Measured against represented raised-hood parts with exact restored R103 outlets and I17 guide relief, plus actual 1611 bearing and provisional wheel core/shaft allowances; Rhino tire treated separately as intended contact. Actual upper rotor traction, installed mounts, wiring and timing still omitted. Hard-sphere gaps use mesh. Diagnostic groups only isolate known interference; no actual part is removed. HOLD.'))
if __name__=='__main__':scan()
