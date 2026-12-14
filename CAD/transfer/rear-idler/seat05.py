"""I05. Separate stationary center contact from four identical lift contacts. One fixed beam shares two screws. HOLD."""
from gap05 import *
from scipy.optimize import brentq, minimize_scalar
import itertools
RP,RN=rig.RADII.values()
OFF=1.55; NOSE=1.; YN=7.3; FLOOR05=45.65
def noses():
 zm,zn=[Zbed(r,0.)for r in [RP,RN]]
 z=(zm+zn)/2-((RN+NOSE)**2-(RP+NOSE)**2)/(2*(zn-zm))
 u=sqrt((RP+NOSE)**2-(zm-z)**2)
 return u,sqrt(u*u-YN*YN),z
RHO,XP,ZP=noses()
XBACK=-15.58;PT=3.2;HOLE=4.50;REAR=-16.82;FORE=-8.85
def slot05(lo=39.,hi=64.):
 q=boundsbox([REAR,-HOLE,lo],[FORE,HOLE,hi]).solids()[0]
 return q.fillet(.85,q.edges().filter_by(b.Axis.Z))
def fixed05():
 # Back face at XBACK is the common build plane of the cross member and two mounting feet.
 # The upper forward edge of a 6.4-wide upright forms the two-ball tangent.
 bdy=boundsbox([XBACK,-86.,BOTTOM-8],[-8.8,86.,BOTTOM])
 for y in (-80.,80.):
  bdy=bdy.fuse(boundsbox([XBACK,y-6.,BOTTOM-8],[-.3,y+6.,BOTTOM]))
  bdy=bdy.cut(cyl((XR-16,y,BOTTOM-9),(0,0,1),2.20,10.))
 tab=boundsbox([XBACK,-PT,BOTTOM-.5],[-RHO+NOSE,PT,ZP+NOSE]).solids()[0]
 # Round only the front top edge. Leave the back plane flat.
 edge=[e for e in tab.edges() if abs(e.center().X+RHO-NOSE)<1e-6 and abs(e.center().Z-ZP-NOSE)<1e-6]
 assert len(edge)==1
 tab=tab.fillet(NOSE,edge)
 u=bdy.fuse(tab).clean()
 assert u.is_valid and len(u.solids())==1
 return u.solids()[0]
def pads05():
 p=boundsbox([XP-NOSE,YN-NOSE,45.2],[XP+3.0,8.5,ZP-OFF+NOSE]).solids()[0]
 p=p.fillet(NOSE,[e for e in p.edges()if max(v.Z for v in e.vertices())>45.21])
 return [p,p.mirror(b.Plane.XZ),p.mirror(b.Plane.YZ),p.mirror(b.Plane.YZ).mirror(b.Plane.XZ)]
def fork05():
 f=fork()
 f=f.cut(slot05(),boundsbox([-13.5,-8.5,FLOOR05],[32.,8.5,55.])).clean()
 f=f.fuse(*pads05()).clean()
 assert f.is_valid and len(f.solids())==1
 return f.solids()[0]
def new05(plate=True):
 m=make(plate,False);f=fork05();m['J/Fork'].update(master=f,s=f,key='I05_MovingSeat',sku='P4 with symmetric lift contacts')
 add(m,'J/Backstop',fixed05(),'drop','#41cfb3');m['J/Backstop'].update(sku='I05 center tab on cross member')
 for h in (-1,1):
  n='J/ReleaseM4_'+('L'if h>0 else 'R')+'0'
  t=T(XR-DX,h*80,BOTTOM-8+30)
  sku='2800-0004-0030';s=source(sku)
  m[n].update(master=s,T=t,s=mv(s,t),key='v'+sku,sku=sku)
 return m
def back(x,y,r,err=0.):
 return ZP+err+sqrt((r+NOSE)**2-(x+RHO)**2-max(0.,abs(y)-PT)**2)
def low(x,y,r,de=0.):
 return ZP-OFF+de+sqrt((r+NOSE)**2-(YN-abs(y))**2-max(0.,XP-abs(x),abs(x)-XP-2.)**2)
def trial(r,y,db=0.,dt=0.,dm=0.,dh=0.,stopx=0.):
 bed=lambda x:Zbed(r,x,y,R=G.R+db)
 stop=lambda x:back(x-stopx,y,r,dt)
 lift=lambda x:low(x,y,r,dm+dh)
 x0=brentq(lambda x:bed(x)-stop(x),-6.,6.)
 xs=[x0,0.,XP,XP+2.,22.]
 xs=sorted(set(v for v in xs if v>=x0))
 gap=lambda x:bed(x)-lift(x)
 worst=min([(gap(x),x)for x in xs]+[(res.fun,res.x)for a,d in zip(xs,xs[1:]) if d-a>.00001 for res in [minimize_scalar(gap,bounds=(a,d),method='bounded')]])
 return dict(rest_x=x0,rest_z=bed(x0),front_or_rear_gap=worst[0],at_x=worst[1],crest_rise=stop(-RHO+stopx)-bed(x0),first_lift=gap(x0),centered_free_z=lift(0.)-dh)
def prove():
 m=new05(False);f=m['J/Fork']['s'];s=m['J/Backstop']['s']
 out=dict(XP=XP,ZP=ZP,RHO=RHO,drop_to_saddle=OFF,tab_X=[XBACK,-RHO+NOSE],tongue=FLOOR05-42.5,
          fork_volume_mm3=f.volume,tab_volume_mm3=s.volume,bore_checks_mm3=[common(f,cyl((-24.,y,41.),(1,0,0),2.20,8.))for y in [-26.,-10.,10.,26.]])
 print('dims',out,flush=True)
 j=packed(m,'I05')
 # Sweep includes X drift from a 10-tooth polygon. The rack is not yet mounted to that drive.
 owner=Set({n:q for n,q in j.items()if n!='J/Fork'})
 span=8/(2*math.sin(pi/10))-DXPIN
 tally={};count=0
 for label,dx in [('original',0.),('polygon_min',-span)]:
  z=[Set(tr({'J/Fork':j['J/Fork']},T(dx,0,h))).cross(owner,.05)for h in np.arange(0.,135.001,.5)]
  count+=sum(a['pairs']for a in z)
  tally[label]=dict(samples=len(z),min=min(z,key=lambda q:q['nearest_mm']),narrow=sum(a['narrow']for a in z),contacts=sum(bool(a['flags'])for a in z))
 out['travel']=tally;out['pairs']=count
 print('travel',tally,flush=True)
 out['beam_vs_robot']=Set({'J/Backstop':j['J/Backstop']}).cross(Set(site()[0]),1.)
 out['beam_vs_idler_except_stock_seats']=Set({'J/Backstop':j['J/Backstop']}).cross(Set({n:q for n,q in j.items()if not n.startswith(('J/Backstop','J/Block','J/ReleaseM4'))}),.1)
 out['tab_fork_swept_min_Y']=HOLE-PT
 print('beam',out['beam_vs_robot'],out['beam_vs_idler_except_stock_seats'],flush=True)
 report(HERE/'evidence/seat05.json',out)
 for mode,r in rig.RADII.items():
  modes={}
  nominal=[dict(y=y,**trial(r,y))for y in (-1.,-.5,0.,.5,1.)]
  modes['nominal']=nominal
  trials=[dict(y=y,db=b,dt=t,dm=u,dh=h,stopx=x,**trial(r,y,b,t,u,h,x))for y,b,t,u,h,x in itertools.product((0.,1.),(-.20,.20),(-.15,.15),(-.15,.15),(-.15,.15),(-.15,.15))]
  modes['stress']={k:[min(c[k]for c in trials),max(c[k]for c in trials)]for k in ('rest_x','front_or_rear_gap','crest_rise','first_lift')}
  modes['trials']=len(trials);modes['early']=sum(c['front_or_rear_gap']<0. for c in trials)
  modes['native']=[]
  for a in nominal:
   y=a['y']
   for state,x,z in [('seat',a['rest_x'],a['rest_z']),('lifted',0.,a['centered_free_z']),('approach',a['at_x'],Zbed(r,a['at_x'],y))]:
    p=b.Vertex(x,y,z);fd=f.distance_to(p)-r
    sd=s.distance_to(p)-r if state!='lifted' else None
    modes['native'].append(dict(y=y,state=state,x=x,z=z,fork=fd,stop=sd))
  print(mode,'nominal',nominal[2],nominal[-1]['rest_x'],'stress',modes['stress'],'early',modes['early'],'native minimum',min(u['fork']for u in modes['native']),flush=True)
  out[mode]=modes;report(HERE/'evidence/seat05.json',out)
 out['scope']='Nominal rigid load model plus independent sensitivity corners. Moving fork center assumed at rest. Fore/aft polygon extremes shown separately. Bearing play, tracking, deflection, angular lag, centering force and inertia pending. Old chain lanes excluded because rejected.'
 report(HERE/'evidence/seat05.json',out)
 picture(j,'I05-bridge.png','I05    /    A fixed stop between the two tracks','Cross member shares the rear two M4 bolts     •     Four lift pads in orange     •     Chain lane change required',eye=(-1.0,-1.05,.87),focus=(8,0,42),span=208.)
 picture({**select(j,['drop','remove','belt','fixed']),**tr(select(j,['fork']),T(0,0,19))},'I05-close.png','I05    /    Center stop and lift clearance','Fork raised 19 mm to expose the center tab     •     Section of the idler and bed only',eye=(1.2,-1.50,1.5),focus=(2,0,49),span=105.)
if __name__=='__main__':prove()

