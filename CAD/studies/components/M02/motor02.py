"""M02 service-in-place: two sliding fasteners and one short lock slot.
Referenced from C23 or compatible P01, no irreversible C23 modification.
"""
from arm23 import *
from pathlib import Path
LEN=275.; CC=(LEN-80.)/2.; A=45.;DX=DZ=2**-.5;MX=CC*DX;MZ=-CC*DZ
SLOT=(-.6,.6);SERVICE=-13.5; GATE=16.60
POSTS=((39.,26.),(59.,-26.))
YW=76.; CY=84.50; CZ=BH-Z0
def at(s,h):return (s*DX+h*DZ,-s*DZ+h*DX)
def rc(pts,y,t,rad=5.):
 q=sheet(pts,y,t);return q.fillet(rad,q.edges().filter_by(b.Axis.Y))
def moving(n):return n in ('Can','Output','MotorMount','Motor_HTD','Motor_lead') or n.startswith('Motor_face_')
def retrofit(m,adj=0.):
 assert SLOT[0]<=adj<=SLOT[1] and P['plate_t']==3.43 and P['deck_foot_x']==[35.,100.]
 assert abs(m.ps['MotorMount'].tr.position.Y-64.)<1e-5
 for k in list(m.ps):
  if k.startswith(('Spine_Motor_','Cap_pillar_','Cap_base_','Cap_screw_')) or k in ('Belt','DriveGuard','Spine','Tower_L','SeatBolt_RRotor_16_-16'):
   del m.ps[k];m.tools.pop(k,None)
 m.bolt('SeatBolt_RRotor_-16_-16',8,(-16,B0,-16),'+Y','Journal_RRotor','static')
 t=P['plate_t'];a=m.add;org=m.ps['MotorMount'].tr.position
 shift=T(MX+adj*DX,64.,MZ-adj*DZ)*T(*(-org))
 for k,v in m.ps.items():
  if moving(k):
   v.tr=shift*v.tr
   if k in m.tools:
    h,u,target=m.tools[k];m.tools[k]=(shift*h,u,target)
 # Retain the OEM left E-clip, leaving a nominal half-mm free space to both the collar and spacer.
 # Keep both wheel centers fixed. Pulse transmission and belt move +1.5 in Y together.
 m.ps['Axle'].tr=T(0.,.5,0.)*m.ps['Axle'].tr
 for n in ('Motor_HTD','Rotor_HTD'):m.ps[n].tr=T(0.,1.5,0.)*m.ps[n].tr
 # Right collar no longer touches a pulley flange at nominal clamp. End projects 0.30 mm; verify physically.
 m.ps['Collar_RRotor'].tr=T(0.,1.70,0.)*m.ps['Collar_RRotor'].tr
 m.ps['Collar_LRotor'].tr=T(0.,2.5,0.)*m.ps['Collar_LRotor'].tr
 a('EndShim_L','1522-0010-0080','spacer',T(0.,-73.,0.),'wheel')
 pin=json.loads(Path(__file__).with_name('m02oem.json').read_text())
 sku='1522-0010-0090';p=Path(__file__).with_name(sku+'.step')
 if not p.is_file():p=CACHE/(sku+'.step')
 assert sha(p.read_bytes())==pin[sku][3]
 a('EndShim_R',b.import_step(p),'spacer',T(0.,73.5,0.),'wheel','stock',sku)
 # Shared cheeks: no added carrier arm, no motor cross tie. The left wall steps
 # up to clear the complete block and its pulley at the service station.
 R=[(-68,CZ),(94,CZ),(98,CZ+6.),(98,28.),(-21.,28.),(-68.,-24.)]
 L=[(-68,CZ),(22.,CZ),(32.,-32.),(98.,-32.),(98.,42.),(47.,42.),(20.,28.),(-21.,28.),(-68.,-24.)]
 cutsL=list(m.cuts[-1])
 assert bounds(cutsL[-5])[0,0]<-38. and bounds(cutsL[-5])[1,0]>8.,'C23 foot-window order changed'
 cutsL.pop(-5)
 left=rc(L,-B0,t).cut(*cutsL);a('Tower_L',left,'guide',T(),'static','plate',entry='Flat upper support; profile relieved for drive removal.')
 cuts=[ycut(x-X0,CZ+j) for x in (35.,100.) for j in (8.,32.)]
 cuts += [ycut(AX,0,12.5),ycut(34.,0.)]
 cuts += [ycut(x+i,j) for x in (0.,AX) for i in (-16.,16.) for j in (-16.,16.) if not(x==0 and i==16 and j==-16)]
 def run(r,y,t,c=CC+SLOT[1]):return slot(0.,0.,r,(0.,c),A,y,t)
 cuts.append(run(GATE,YW-1,t+2))
 for i,j in [(-16.,-16.),(16.,16.),(16.,-16.)]:
  key='Spine_Lock' if i!=j else 'Spine_Slide_'+('L' if i<0 else 'R')
  m.bolt(key,8,(MX+i+DX*adj,B0,MZ+j-DZ*adj),'+Y','MotorMount','module')
  cuts.append(slot(MX+i,MZ+j,2.2,SLOT if i!=j else (SERVICE,SLOT[1]),A))

 r=80./(2*math.pi)
 a('Belt',run(r+1.35,CY-4.5,9.,CC+adj).cut(run(r-.60,CY-5.,10.,CC+adj)),'aqua',T(),'module','envelope','3412-0009-0275','9 mm nominal belt envelope only; loosened state not a manufactured belt shape.')
 # Two customer-accessible cap screws, stock captive posts unchanged by service.
 top=B0+24.
 def bevel(s,mx):
  cut=box(0,0,0,400.,500.,500.)
  return s.cut(mv(cut,Z(45.)*T((mx-X0)/sqrt(2)+200.,0.,0.)))
 guard=bevel(run(19.,B0+.2,top+2.-B0-.2),276.).cut(bevel(run(16.8,B0-.1,top-B0+.1),273.))
 # Through relief only where adequate. No dependence on moving fasteners.
 relief=[]
 for xx,zz,origin in [(0.,0.,True),(MX,MZ,False)]:
  for i in (-16.,16.):
   for j in (-16.,16.):
    if (origin and i>0 and j<0) or (not origin and i<0 and j>0):continue
    relief.append(slot(xx+i,zz+j,4.35,(0.,0.) if origin else SLOT,A,B0-.1,4.9))
 guard=guard.cut(*relief)
 for i,(q,h) in enumerate(POSTS):
  x,z=at(q,h);key=str(i)
  lo,hi=sorted((h,math.copysign(14.5,h)));x1,z1=at(q,lo)
  guard=guard.fuse(slot(x1,z1,6.,(0.,hi-lo),A-90,top,2.))
  cuts.append(ycut(x,z))
  a('Cap_pillar_'+key,'1516-4008-0240','silver',T(x,B0,z),'module')
  m.bolt('Cap_base_'+key,8,(x,YW,z),'-Y','Cap_pillar_'+key,'module')
  m.bolt('Cap_screw_'+key,8,(x,top+2,z),'+Y','Cap_pillar_'+key,'module')
 guard=guard.cut(*cuts[-len(POSTS):]);spine=rc(R,YW,t).cut(*cuts)
 for n,s in [('Tower_L',left),('DriveGuard',guard),('Spine',spine)]:assert s.is_valid and len(s.solids())==1,(n,s.is_valid,len(s.solids()))
 a('DriveGuard',guard,'dark',T(),'module','print',entry='Two external cap screws. Full outer face flat. Does not hold a motor or axle.')
 a('Spine',spine,'guide',T(),'module','plate',entry='Flat right drive cheek. Ø4.4 run slots and through belt passage, no transverse bracket.')
 # Never accept a floating pitch stand as a successful clearance check.
 for x in (AX-16.,AX+16.):
  for z in (-16.,16.,32.):
   assert all(left.is_inside((x+4.*cos(rad(k)),-B0+t/2,z+4.*sin(rad(k))))for k in range(0,360,30)),(x,z)
   assert not left.is_inside((x,-B0+t/2,z)),(x,z)
 return m
def make(adj=0.,fast=True):
 from yaw02 import Integrated
 return Integrated(fast=fast,upper=retrofit(Lower(),adj))
if __name__=='__main__':
 m=make();print('M02',len(m.ps),len(m.tools))
