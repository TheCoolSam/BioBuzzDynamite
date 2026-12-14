"""RAGNAR I10 packaging: shared rear bed/lift bearing bridge to avoid redundant support collisions. HOLD."""
from lower09_support import *
def parts():
 d=support()
 old=assembly06()
 for sign,key in ((1,'L'),(-1,'R')):
  # Share the two existing rear-bed posts; one new aft stock post grounds the new axle seat.
  d.pop(f'Support/Post{sign}/16.0')
  d.pop(f'Support/Block{sign}')
  bed=old[f'J/Block_{key}']['s']
  cy=YB*sign
  bottom=25.57;tt=40.57
  ya,yb=sorted((77.5*sign,86.*sign))
  rear=boundsbox([-54.50,ya,bottom],[-14.,yb,tt])
  dome=cyl((LX,ya,LZ),(0,1,0),11.,yb-ya)
  # Both footprints share the outer Y=86 mm face, a candidate flat print orientation.
  bridge=boundsbox([-21.5,ya,bottom],[-9.,yb,tt])
  q=bed.fuse(rear,dome,bridge).clean().cut(cyl((LX,cy-5,LZ),(0,1,0),7.02,10),cyl((LX-SPAN,cy,bottom-1),(0,0,1),2.2,17)).clean()
  assert q.is_valid and len(q.solids())==1
  add(d,'Shared/Bridge'+str(sign),q,'bridge','#26ada3')
 return d
def main():
 q=parts();p=packed(q,'I10');f=prep()
 for k in ('J/Block_L','J/Block_R','J/StationaryYawBase'): f.pop(k)
 # Intended seating of retained rear-bed hardware is checked separately in BRep, not ranked as unintended interference.
 contacts={k:f.pop(k) for k in list(f) if k.startswith(('J/Bearing','J/FixedM4','J/ReleaseM4','J/Leg'))}
 x=LX-sqrt(45**2-11**2)
 a=build((170.,53.,x,0.),70,True)
 a['Drive/5M_Belt']['key']='Belt170_70'
 pdrive=packed(a,'I09')
 result=dict(
  static={k:detail(select(p,[k]),f,.005) for k in ('posts','bearings','bridge')},
  drive={k:detail(select(p,[k]),select(pdrive,['pulleys','loop','motor']),.005)for k in ('posts','bearings','bridge')},
  expected_contact_probe=detail(select(p,['bridge']),contacts,.005),motion=[])
 for h in (0.,1.,2.,3.,4.,5.,6.,7.,8.,12.,24.,64.):
  m={**packed(carrier08(h),'I08'),**packed(move_chain(h),'I08')}
  result['motion'].append(dict(rise=h,checks=detail(p,m,.005)))
 result['scope']='6 stock/new candidate placements. I10 brackets rendered with real bearing parts; both shafts and tested drive geometry represented except their intended bore contacts. The removed I06 blocks are replaced with shared supports. No block strength, fit, shaft thrust retention, backing hardware, motor mount, loaded or removal proof. HOLD.'
 print('I10', [(k,x['nearest_mm'],x['nearest_pair'])for k,x in result['static'].items()],[(k,x['nearest_mm'],x['nearest_pair'])for k,x in result['drive'].items()],min((a['checks']['nearest_mm'],a['rise'],a['checks']['nearest_pair'])for a in result['motion']),flush=True)
 report(HERE/'evidence/lower10_bridge.json',result)
 J={n:v for n,v in f.items()if n.startswith(('J/Rear16','J/Backstop','J/Collar','K/RL_axle'))}
 focused = {**p,**pdrive,**J,**{k:v for k,v in packed(move_chain(0.),'I08').items()if rig.bound(v)[0,2]<62}}
 picture(focused,'I10-bridge-dark.png','I10   /   Shared bearing bridge study','One flat bridge each side, shared with bed idler   •    Gearbox not mounted   •    HOLD',eye=(-1.45,1.3,1.0),focus=(-27,16,38),span=239.)
if __name__=='__main__':main()
