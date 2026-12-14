"""RAGNAR I11. Thin motor plate using candidate existing wheel-bridge landings. HOLD."""
from lower10_bridge import *
FACE=53.14
Z0=48.
X0=LX-sqrt(45**2-11**2)
TH=3.43
STOCK='1145-0004-0032'
STOCK_DIR=HERE/'stock11'
HX=X0-16.
LB=(32.,64.)
def square():
 f=STOCK_DIR/(STOCK+'.brep')
 if f.is_file():return b.import_brep(str(f))
 s=b.import_step(str(f.with_suffix('.step')))
 b.export_brep(s,str(f))
 return s
def hole(x,z,y,r=2.2,l=6.):
 return cyl((x,y,z),(0,1,0),r,l)
def capsule_x(x,z,y,r,w,h):
 return (boundsbox([x-w,y,z-r],[x+w,y+h,z+r]).fuse(*[hole(x+d,z,y,r,h)for d in (-w,w)])).clean()
def buildplate():
 # Hardware geometry: +X straight slot permits ±2 mm motor travel.
 q=boundsbox([X0-22,FACE,Z0-21],[X0+15,FACE+TH,Z0+21])
 q=q.cut(capsule_x(X0,Z0,FACE-1.,5.2,2.,TH+2.))
 for i,j in product((-8.,8.),repeat=2):
  q=q.cut(capsule_x(X0+i,Z0+j,FACE-1.,2.2,2.,TH+2.))
 for z in LB:q=q.cut(hole(HX,z,FACE-1.))
 q=q.clean()
 assert q.is_valid and len(q.solids())==1
 return q
def assembly():
 p={}
 add(p,'Mount/Flat6061',buildplate(),'plate','#1fb6a8')
 s=square();B=box(s);sp=np.diff(B,axis=0)[0];i=np.argmax(sp)
 assert abs(sp[i]-32.)<.01 and all(abs(sp[j]-8.)<.01 for j in range(3) if j!=i),(sp,i)
 R=[Z(90.),mat(),X(-90.)][i]
 for z in LB:
  put(p,'Mount/Square'+str(z),STOCK,s,T(HX,FACE+TH+16.,z)@R@T(*(-B.mean(axis=0))),'posts','#a8b8cc')
 # Two screw body/head envelopes into each stock rail, not literal thread cuts.
 for z in LB:
  add(p,'Mount/PlateScrew'+str(z),hole(HX,z,FACE-4.,3.5,4.).fuse(hole(HX,z,FACE,2.,8.)),'bracebolts','#f6b058')
  yy=FACE+TH+32.+TH
  add(p,'Mount/BridgeScrew'+str(z),hole(HX,z,yy,3.5,4.).fuse(hole(HX,z,yy-8.,2.,8.)),'bracebolts','#f6b058')
 return p
def run():
 world=prep()
 orig=world['K/RL_bridge']
 bridge=mv(restore(orig['key']),np.array(orig['T'])); boredata=[]
 c=bridge
 for z in LB:
  cut=hole(HX,z,87.)
  a=common(bridge,cut)
  if a<pi*2.2**2*TH-1e-5:
   print('land-warning: bore not full thickness',z,a,flush=True)
  pt=b.Vertex(HX,box(bridge)[0,1],z)
  edge=min(e.distance_to(pt)for e in bridge.edges())
  boredata.append(dict(z=z,available_removed_volume_mm3=a,axis_to_nearest_edge=edge,ideal=pi*2.2**2*TH))
  c=c.cut(cut).clean()
 assert c.is_valid and len(c.solids())==1
 frame={n:q for n,q in world.items() if n!='K/RL_bridge'}
 new=assembly();_m={}
 add(_m,'Frame/RL_bridge_with_bores',c,'landing','#888b9a')
 pb=packed(_m,'I11')
 # Check fixed surrounding parts and unavoidable separation from belt guard—not intended face joints.
 p=packed(new,'I11')
 prints={}
 for k in ('plate','posts','bracebolts'):
  pp=select(p,[k]);prints[k]=detail(pp,frame,.01)
 print('BORE',boredata,flush=True)
 print('FIXED',[(n,a['nearest_mm'],a['nearest_pair'],a['flags'])for n,a in prints.items()],flush=True)
 rows=[]
 for delta in (-2.,-1.,0.,1.,2.):
  x=X0+delta;n=80+2*hypot(x-LX,11.)
  w=build((n,FACE,x,0.),70.,True);w['Drive/5M_Belt']['key']='I11Belt'+str(delta)
  d=packed(w,'I11')
  bar={k:v for k,v in d.items()if k not in ('Drive/Motor','Drive/5M_Belt')}
  # Only nominal installed belt; off-nominal slot poses are unbelted service/tension witnesses.
  if delta==0.:bar['Drive/5M_Belt']=d['Drive/5M_Belt']
  t={k:detail(select(p,[k]),bar,.01)for k in ('plate','posts','bracebolts')}
  around=detail(select(p,['posts','bracebolts']),select(d,['motor']),.01)
  plate_motor=detail(select(p,['plate']),select(d,['motor']),.01)
  row=dict(dx=delta,ideal_belt_pitch_length_mm=n,static=t,posts_vs_motor=around,motor_face_contact_probe=plate_motor)
  rows.append(row)
  print('SLOT',delta,[(k,round(a['nearest_mm'],4),a['nearest_pair'])for k,a in t.items()],around['nearest_mm'],plate_motor['nearest_mm'],flush=True)
  report(HERE/'evidence/mount11.json',dict(boredata=boredata,fixed=prints,poses=rows,scope='Local motor and flat plate study with drilled load-bearing aluminum bridge. No motor screw selection, bracket fatigue, axial shaft retention, service or loaded tension proof. HOLD.'))
 # Tools for posts are approached from both sides of the actual grounded candidate.
 t={}
 for z in LB:
  add(t,'Tool/Inner'+str(z),hole(HX,z,FACE-100.,3.8,96.),'tools')
  yy=FACE+TH+32.+TH+4.
  add(t,'Tool/Outer'+str(z),hole(HX,z,yy,3.8,95.),'tools')
 tt=packed(t,'I11')
 g=build((170.,FACE,X0,0.),70.,True);g['Drive/5M_Belt']['key']='I11Belt0.0';pg=packed(g,'I11')
 service=detail(tt,{**frame,**pg},.01)
 core=loadjson(HERE/'evidence/mount11.json');core['service']=service
 report(HERE/'evidence/mount11.json',core)
 print('TOOLS',service,flush=True)
 focus={k:v for k,v in frame.items() if k in ('K/RL_barrel','K/RL_axle','J/Block_L','J/Backstop')}
 picture({**focus,**pg,**p,**pb},'I11-motor-mount-dark.png','I11   /   Thin motor plate and stock beam feet','Two threaded square beams ground into the inner bearing bridge  •  Engineering study only',eye=(-1.23,1.34,1.2),focus=(-57,65,49),span=245.)
if __name__=='__main__':run()
