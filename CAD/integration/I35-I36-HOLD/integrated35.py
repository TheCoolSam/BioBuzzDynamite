"""I35 review: first combined in-place ball route and hardware manifest. All HOLD."""
import csv
from upper33_motion import *
import mount13 as mount
import mount11 as mbase
import lower10_bridge as bridge
import retainer13 as ret
from itertools import product
PREV=loadjson(HERE/'evidence/upper_height_seed.json')
OUT=Path(os.getenv('RAGNAR_I35_OUT','audit_i35'))
OUT.mkdir(exist_ok=True)
EXCLUDED={
 'legacy hood, guide and outlet':'replaced by R98 raised H and I21/I34 guide/outlets',
 'original underside yaw plate':'superseded by represented I06 drilled yaw plate',
 'I06 left/right single bed blocks and old fork':'I10 shared bearing bridges and I08B eight-fastener moving carrier',
 'R53 fixed and rotating feeders':'rejected architecture, replaced by I08B and I33 candidate',
 'original battery strap, battery shoe and harness':'do not match relocated pack; real restraints and wiring unmodeled',
}
OPEN=['receiver drive, keeper, final pin/actuator and stop','lift top shaft support and drive stops/sensors','front bed belt drive and lower anti-double-feed sensor/positive containment','secured battery and full withdrawal/strap','complete new harnesses and strain relief','Flower ramp deployment and fastening, complete tooling/guards','part tolerance, physical fit, rigid load, repeatable feed and repair']
def library(j):
 p={}
 bed=assembly06()
 for key in ('J/Fork','J/Block_L','J/Block_R'):
  del bed[key]
 p['bed/rear']=packed_ram(bed,'I35bed')
 p['lift/lower bridge']=packed_ram(bridge.parts(),'I35bridges')
 mbase.HX=-95.5;mbase.LB=(34.,62.)
 mounts=mbase.assembly();mounts.pop('Mount/Flat6061')
 add(mounts,'Mount/HeelPlate',mount.newplate(),'plate','#27bdb1')
 p['lift/motor mount']=packed_ram(mounts,'I35mount')
 d=bridge.build((170.,53.14,mbase.X0,0.),70.,True)
 p['lift/power']=packed_ram(d,'I35power')
 p['lift/retention']=packed_ram(ret.current(0.),'I35ret')
 return p
def upper(j,mode,pitch,yaw,guide):
 _,fa,fb,fc,fd=A.assemble(j.v,j.R,j.C,mode,pitch)
 hard={**fa,**fb,**fc,**fd}
 n=mode=='Nectar'
 local={}
 add(local,'I/Guide',mv(guide,T(0.,28.*n,0.)))
 for sign in (-1,1):
  key=f'H/Outlet_{sign}'
  src=b.import_brep(str(HERE/f'I21-outlet-{sign}-local-HOLD.brep'))
  add(local,key,mv(src,hard[key]['T']))
  slide,root,pins,bearing,shaft=make(sign,21.,56.5)
  for k,solid in [('Slide',slide),('Bearing',bearing),('ShaftAllowance',shaft)]:
   add(local,f'Receiver/{sign}/{k}',mv(solid,T(0.,sign*7.5*n,0.)))
  for k,solid in [('Root',root),('GuidePinA',pins[0]),('GuidePinB',pins[1])]:
   add(local,f'Receiver/{sign}/{k}',solid)
 # Same stock tire definition and mesh bank as the I22 contact check, not cylinders.
 import scene_i as si
 t={};cache=HERE/'derived'/'I22Pollen_P11_Gecko32Center45.npz'
 data=np.load(cache)
 si.repo['I35-Gecko32']=(data['v'],data['f'])
 for sign in (-1,1):
  t[f'Receiver/{sign}/Gecko32']=dict(T=T(10.,sign*(54. if n else 46.5),216.),key='I35-Gecko32',unit='intended wheel',col='#30456b',sku='3632-4008-0032')
 hard.update(packed_ram(local,f'I35upper-{mode}-{pitch:g}'))
 return tr({**hard,**t},Z(yaw))
def world(j,mode,pitch,yaw):
 # Patch only the present battery with the forward candidate; not mounted.
 f=A.scene(j.v,mode,pitch,yaw)
 for key in list(f):
  if key.startswith(('H/','K/Strap','K/Shoe','K/Cable')) or key=='Y/YawBase': del f[key]
 f['K/Pack_Forward']=rig.placed(f.pop('K/Pack'),np.array(loadjson(HERE/'reference/pack.json')['transform']))
 return f
def rows(groups):
 return [dict(group=k,part=n,sku=q['sku'],unit=q['unit'],pose=q['T'],bbox=rig.bound(q)) for k,m in groups.items() for n,q in m.items()]
def run():
 j=A.Joined();g=b.import_brep(str(HERE/'I34-guide-sweep-HOLD.brep'));built=library(j)
 metrics=[];states=[]
 for mode in ('Pollen','Nectar'):
  h=next(v['stroke']for v in PREV[mode]['trials']if v['receiver_z']==216.)
  for pitch,yaw in ((-20.,0.),(-20.,-145.),(-20.,-90.),(-20.,90.),(-20.,145.),(0.,0.),(20.,0.)):
   fr=world(j,mode,pitch,yaw);up=upper(j,mode,pitch,yaw,g)
   for rise in (0.,h/2,h):
    lower={**packed_ram(carrier08(rise),'I35Carrier'),**packed_ram(move_chain(rise),'I35Chain')}
    parts={'frame/yaw/intake':fr,**built,'lift/carrier and phased chains':lower,'raised hood and stock receiver':up}
    all_parts={n:q for group in parts.values()for n,q in group.items()}
    assert len(all_parts)==sum(map(len,parts.values()))
    cross=Set(lower).cross(Set(up),.005)
    frup=Set(up).cross(Set({n:q for n,q in fr.items()if n.startswith(('P/','K/'))}),.005)
    z=rig.size_report(all_parts); actual=np.diff(z['minmax'],axis=0)[0]
    rv=dict(mode=mode,pitch=pitch,yaw=yaw,lift_rise=rise,counts={k:len(v) for k,v in parts.items()},extents=actual,cube_spare=457.2-actual,limit_parts=z['limit_parts'],lift_vs_upper=cross,upper_vs_frame_intake=frup)
    metrics.append(rv)
    if yaw==0 and pitch==-20 and (rise==0 or rise==h):
     r=rows(parts); name=f'{mode}-{rise:g}'
     report(OUT/f'placement-{name}.json',dict(mode=mode,pitch=pitch,yaw=yaw,rise=rise,rows=r))
     states.append(name)
     if mode=='Pollen' and rise==0:
      picture(all_parts,OUT/'I35-integrated-dark.png','RAGNAR V2  /  COMBINED AUDIT SCENE','Pollen down  •  Not a build release  •  Absent parts listed in the audit',eye=(1.28,-1.61,.87),size=(1280,890))
    print(mode,pitch,yaw,rise,len(all_parts),cross['nearest_mm'],len(cross['flags']),frup['nearest_mm'],len(frup['flags']),flush=True)
    report(OUT/'I35-integrated-audit.json',dict(status='HOLD',excluded=EXCLUDED,missing=OPEN,states=states,samples=metrics,scope='Placed review scene with named parts. Not complete. Not a full self-collision scan. Physical feed, tolerances, exact fit, stiffness and fabrication unverified. Some geometric hardware is provisional.'))
if __name__=='__main__':run()
