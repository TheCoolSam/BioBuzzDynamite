"""HOLD: identify an installed flange-seat position compatible with both feed sizes."""
from handoff21_stock_bearing import *
from upper28_routes import arm,U,RAY
def run():
 j=A.Joined()
 guide=b.import_step(str(HERE/'I17-guide-relief-HOLD.step'))
 ray=np.array([-2**-.5,0.,2**-.5])
 stock=source('1611-0514-4008')
 origin=box(stock).mean(axis=0)
 prev=loadjson(HERE/'evidence/upper_height_seed.json')
 rows=[]
 for name,r in rig.RADII.items():
  trial=next(v for v in prev[name]['trials'] if v['receiver_z']==216.)
  drift,_=phase(trial['stroke'])
  for bearing in (22.,):
   arms={}
   for sign in (-1,1):
    c=np.array([10.,sign*(46.5 if name=='Pollen'else 54.),216.])
    q=c+ray*bearing
    a=mat(b.Plane(origin=tuple(q),z_dir=tuple(ray)).location*b.Rot(90,0,0))@T(*(-origin))
    add(arms,f'{sign}/stock bearing',mv(stock,a))
    # Nominal outboard flange seats against plate's upper axial face.
    center=q+ray*(1.5-3.43/2)
    solid=A.cylinder(center,ray,9.05,3.43).cut(A.cylinder(center,ray,7.05,5.43))
    # Open the inward sector; the keeper is not yet represented.
    flat=4.0
    notch=b.Pos(center[0],center[1]-sign*(flat+6),center[2])*b.Box(40,12,40)
    E=np.array([0.,sign,0.])
    y0=abs(center[1])
    a=center+5*U+5.5*E
    m=center+21*U+(66-y0)*E
    e=np.array([30.,sign*70.,224.])
    end=np.array([30.,sign*75.5,224.])
    def link(a,c0):
     x=c0-a
     side=np.cross(x,E)
     if np.linalg.norm(side)<1e-8: side=np.array([0.,0.,1.])
     pl=b.Plane(origin=tuple((c0+a)/2),x_dir=tuple(x),z_dir=tuple(side))
     return pl.location*b.Box(float(np.linalg.norm(x))+1,8,3.43)
    bore=A.cylinder(center,ray,7.05,5.43)
    solid=solid.fuse(arm(a,m),link(m,e),link(e,end)).cut(bore,notch).clean()
    assert solid.is_valid and len(solid.solids())==1
    if os.getenv('EXPORT_I30')=='1':
     b.export_brep(solid,str(HERE/f'I30-{name}-{sign}-HOLD.brep'))
    add(arms,f'{sign}/seat',solid)
    add(arms,f'{sign}/shaft allowance',A.cylinder(c+ray*((bearing+8.5)/2.),ray,4.65,bearing-1.5))
   recv=packed(arms,f'I30fused{name}-{bearing:g}')
   balls=BallSet(recv);rigid=Set(recv)
   cads=[]
   for pitch in (-20.,0.,20.):
    _,f,z,m,l=A.assemble(j.v,j.R,j.C,name,pitch)
    mm={}
    for side in (-1,1):
     key=f'H/Outlet_{side}'
     add(mm,key,mv(b.import_brep(str(HERE/f'I21-outlet-{side}-local-HOLD.brep')),m[key]['T']))
    add(mm,'I/Guide',mv(guide,T(0.,28. if name=='Nectar'else 0.,0.)))
    hood={**f,**z,**m,**l,**packed(mm,'I19'+name+str(pitch))}
    land={n:hood.pop(n) for n in ('H/Spine','H/Tower_L')}
    # Verify native seat-to-pad overlap independently; do not hide the target.
    mates={}
    for sign,key in ((-1,'H/Tower_L'),(1,'H/Spine')):
     a0=arms[f'{sign}/seat']['master']
     t0=j.solid(land[key])
     mates[key]=dict(distance_mm=a0.distance_to(t0),overlap_mm3=common(a0,t0))
    cads.append(dict(pitch=pitch,landing=mates,**rigid.cross(Set(hood),.01)))
   worst=[float('inf')];over=0;ct=0
   for y,az in product((-1.,0.,1.),np.arange(-145.,145.01,2.5)):
    h=low(0.,y,r)+trial['stroke'];yaw=np.deg2rad(az)
    x0=drift*cos(yaw)+y*sin(yaw);y0=-drift*sin(yaw)+y*cos(yaw)
    last=trial['required_lateral_mm']
    for x in np.linspace(0.,last,int(np.ceil(last/.45))+1):
     xyz=[x+x0,y0,h+x*np.tan(np.deg2rad(35.))]
     gap,n,_,_=balls.gap(np.asarray(xyz),r)
     if gap<worst[0]:worst=[gap,n,az,y,xyz]
     over+=int(gap<-.05);ct+=1
   rows.append(dict(mode=name,bearing_axial_mm=bearing,hard=cads,ball_nearest=worst,ball_overlap_samples=over,ball_count=ct))
   print(name,bearing,worst,over,min((t['nearest_mm'],t['nearest_pair'])for t in cads),flush=True)
   report(HERE/'evidence/upper30_fused.json',dict(scope='OEM bearing, open 14.1mm seat with 4 mm inward lip setback; grounding route reaches verified stock face; no fasteners, sliding joint or retention, shaft reserve vs represented hard hood at three pitches and sampled ball departure across yaw. No extension to mount yet. No structural test, preload, tolerance qualification, live drive or fabrication release.',rows=rows))
if __name__=='__main__':run()
