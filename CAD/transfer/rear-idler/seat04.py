"""I04 • common gravity seat for field balls on the same P4 fork. HOLD. Rear stops share two tangencies."""
from proof02 import *
from scipy.optimize import brentq,minimize_scalar
import itertools
CS=1.0 # nose fillet
YB=5.5;YF=7.3;XF=8.;XF2=11.
RP,RN=rig.RADII.values()
def seat_centers():
 p,n=[Zbed(r,0.) for r in (RP,RN)]
 z=(p+n)/2-((RN+CS)**2-(RP+CS)**2)/(2*(n-p))
 x=-sqrt((RP+CS)**2-(p-z)**2-YB**2)
 return x,z
XB,ZB=seat_centers()
def dxfront(x):return x-min(max(x,XF),XF2)
def clearance(r,y):
 f=lambda x:Zbed(r,x,y)-sqrt((r+CS)**2-(YF-abs(y))**2-dxfront(x)**2)
 return min([f(0.),f(XF),f(XF2)]+[minimize_scalar(f,bounds=(a,d),method='bounded').fun for a,d in [(0,XF),(XF,XF2),(XF2,30)]])
# round down to 0.01 with at least 0.20 vertical mm free before seating
ZF=math.floor((min(clearance(r,y)for r in (RP,RN) for y in [0.,.5,1.])-.20)*100)/100
def rear(x,y,r,err=0.):
 return ZB+err+math.sqrt((r+CS)**2-(YB-abs(y))**2-(x-XB)**2)
def front(x,y,r,err=0.):
 return ZF+err+math.sqrt((r+CS)**2-(YF-abs(y))**2-dxfront(x)**2)
def rest(r,y=0.,belt_err=0.,rear_err=0.,front_err=0.,home_err=0.):
 a=lambda x:Zbed(r,x,y,R=G.R+belt_err)
 b1=lambda x:rear(x,y,r,rear_err)+home_err
 c=lambda x:front(x,y,r,front_err)+home_err
 xr=brentq(lambda x:a(x)-b1(x),-8.,7.)
 xc=brentq(lambda x:b1(x)-c(x),-7.,7.)
 clear=minimize_scalar(lambda x:a(x)-c(x),bounds=(xr,18.),method='bounded')
 barrier=b1(XB)-b1(xr)
 return dict(seat_x=xr,seat_z=a(xr),free_seated_x=xc,free_base_z=b1(xc)-home_err,run_in_vertical_gap=min(clear.fun,a(xr)-c(xr)),rise_to_takeover=max(0.,a(xc)-b1(xc)),potential_rise_to_walk_over=barrier,gradient_at_rear=(xr-XB)/(a(xr)-ZB-rear_err-home_err),front_first=xc<xr)
def pads():
 # Horizontal top edge and vertical corner fillets meet at the exact spherical noses.
 out={}
 for k,x0,x1,y,z in [('rear',XB-2.0,XB,YB,ZB),('front',XF,XF2,YF,ZF)]:
  s=boundsbox([x0-CS,y-CS,46.0],[x1+CS,8.5,z+CS]).solids()[0]
  edges=[e for e in s.edges()if max(v.Z for v in e.vertices())>46.01]
  q=s.fillet(CS,edges);assert q.is_valid
  out[k+'L']=q;out[k+'R']=q.mirror(b.Plane.XZ)
 return out
def seat():
 base=fork();seat=base.fuse(*pads().values()).clean()
 assert len(seat.solids())==1 and seat.is_valid
 return seat.solids()[0]
def verify():
 p=HERE/'evidence/seat04.json'
 geom=pads();f=seat()
 out=dict(fillet=CS,back=[XB,YB,ZB],front=[XF,XF2,YF,ZF],added_volume_mm3=f.volume-fork().volume,four_hole_volumes=[])
 for y in (-26.,-10.,10.,26.):
  h=cyl((-39.5+8/(2*tan(pi/10))+3.2,y,41),(1,0,0),2.20,8.)
  out['four_hole_volumes'].append(common(h,f))
 print('dims',out,flush=True)
 for nm,r in rig.RADII.items():
  cases=[dict(y=y,**rest(r,y))for y in (-1.,-.5,0.,.5,1.)]
  mode=dict(cases=cases,exact=[])
  for y in [0.,1.,-1.]:
   res=rest(r,y)
   for status,x,z in [('on belt',res['seat_x'],res['seat_z']),('after pickup',res['free_seated_x'],res['free_base_z']),('crest',XF,Zbed(r,XF,y))]:
    t=b.Vertex(x,y,z);a={k:s.distance_to(t)-r for k,s in geom.items()}
    close=f.distance_to(t)-r
    mode['exact'].append(dict(y=y,status=status,x=x,z=z,gap=close,pads=a))
    assert close>=-1e-5
    if status!='crest':assert abs(close)<1e-5
  trials=[]
  # Independent +/- limits for a design sensitivity study. Not tolerances claimed for purchased stock.
  for y,be,re,fe,he in itertools.product([0.,1.],[-.20,.20],[-.15,.15],[-.15,.15],[-.15,.15]):
   trials.append(dict(y=y,belt=be,rear=re,front=fe,home=he,**rest(r,y,be,re,fe,he)))
  mode['perturbed']={k:[min(c[k]for c in trials),max(c[k]for c in trials)]for k in ('seat_x','free_seated_x','run_in_vertical_gap','rise_to_takeover','potential_rise_to_walk_over')}
  mode['premature_contact_cases']=sum(t['run_in_vertical_gap']<0 for t in trials)
  mode['trials']=trials
  out[nm]=mode
  print(nm,cases[2],cases[-1],'perturbed',mode['perturbed'],mode['premature_contact_cases'],flush=True)
  report(p,out)
 out['scope']='Rigid centered rest and one mm offset, supports only. Rear-only nominal tangent plus four contacts on lift. No proof of friction, stopping, settled lateral position, no-load belt height, retention on acceleration, or chain route. Old chain lanes are rejected. Rear top is a shallow detent and continuous drive can override it. Do not fabricate.'
 report(p,out)
 j=make(False,False);j['J/Fork'].update(master=f,s=f,key='seat04')
 q=packed(j,'I04')
 picture({n:q1 for n,q1 in q.items() if n.startswith(('J/Belt','J/Fork','J/Rear','J/REX'))},'I04-seat.png','I04    /    Two rear stops, one fork','Rounded seats integral to the fork     •     Chain planes withheld after interference test     •     Nominal support only',eye=(.99,-1.14,1.36),focus=(4,0,40),span=93.)
if __name__=='__main__':verify()

