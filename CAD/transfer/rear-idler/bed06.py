"""I06 • relieved P4 tongue and fixed contact, same idler. Includes extended duty-driver corridors."""
from seat05 import *
from diagnose05 import direct
from math import sin,cos,pi
APOT=8/(2*tan(pi/10));PITCH=8/(2*sin(pi/10));LAG=PITCH-APOT
FLOOR06=45.50
def fork06():
 # Widen the recess only through the former high slot corners. The rear root and front runner bases remain continuous.
 f=fork().cut(slot05(),boundsbox([-13.5,-16.,FLOOR06],[32.,16.,55.])).clean()
 f=f.fuse(*pads05()).clean()
 assert f.is_valid and len(f.solids())==1
 return f.solids()[0]
def assembly06(plate=True):
 m=new05(plate);f=fork06()
 m['J/Fork'].update(master=f,s=f,key='I06_Fork',sku='I06 relieved P4 saddle')
 return m
def sweep06(f):
 lo,hi=box(f);lo[0]-=LAG
 root=boundsbox(lo,[-39.5+APOT+9.4,hi[1],hi[2]+135.])
 blade=boundsbox([lo[0],lo[1],42.5],hi+[0,0,135.])
 for h in (-1,1):
  blade=blade.cut(boundsbox([XR-G.R-.25,h*15-6.5,30],[40,h*15+6.5,200]))
 slot=boundsbox([REAR,-HOLE,30],[FORE-LAG,HOLE,200.]).solids()[0]
 blade=blade.cut(slot.fillet(.85,slot.edges().filter_by(b.Axis.Z)))
 shape=root.fuse(blade).clean()
 assert shape.is_valid
 return shape
def tools06():
 t={};exit={}
 for x in [XR-16,XR+16]:
  z=BOTTOM-(8 if x<XR else 0)
  for y in (-80.,80.):
   suffix='%.2f_%i'%(x,y)
   add(t,'Checks/Driver'+suffix,cyl((x,y,z-124),(0,0,1),4.,120.))
   add(exit,'Checks/Withdraw'+suffix,cyl((x,y,z-124),(0,0,1),3.55,124.))
 return t,exit
def native(m):
 out={};f=m['J/Fork']['s'];s=m['J/Backstop']['s'];sw=sweep06(f)
 out['slot_relief']=dict(volume=f.volume,removed_vs_I05=fork05().volume-f.volume,remaining_floor=FLOOR06-42.5,polygon_allowance=LAG)
 out['pollen_recheck']=direct(f,'I06')
 out['bores']=[common(f,cyl((-24.,y,41.),(1,0,0),2.2,8.))for y in [-26.,-10.,10.,26.]]
 out['overbound_uncovered_mm3']={}
 for h in [0.,135.]:
  for dx in [0.,-LAG/2,-LAG]:
   r=mv(f,T(dx,0,h)).cut(sw)
   v=0 if not r else sum(i.volume for i in r.solids())
   out['overbound_uncovered_mm3'][str((dx,h))]=v;assert v<1.e-6
 out['prism_vs_spin']={n:sw.distance_to(v['s'])for n,v in rotating().items()}
 out['prism_tab']=sw.distance_to(s)
 out['prism_belts']=[sw.distance_to(m['J/Belt_'+k]['s'])for k in ['L','R']]
 out['mount_interface']={}
 for n in ['Block_L','ReleaseM4_L0','ReleaseM4_L1','Collar_L','Bearing_L','REX168','Belt_L']:
  q=m['J/'+n]['s'];d=s.distance_to(q);out['mount_interface'][n]=dict(d=d,mm3=common(s,q)if d<1.e-5 else 0.)
 print('swept',out['prism_vs_spin'],out['prism_tab'],out['prism_belts'],flush=True)
 print('beam',out['mount_interface'],flush=True)
 report(HERE/'evidence/native06.json',out)
 for name,r in rig.RADII.items():
  hist=[]
  for y in [-1.,-.5,0.,.5,1.]:
   a=trial(r,y)
   for state,x,z in [('arrest',a['rest_x'],a['rest_z']),('pad contact',0.,a['centered_free_z']),('approach min prediction',a['at_x'],Zbed(r,a['at_x'],y))]:
    p=b.Vertex(x,y,z);d=f.distance_to(p)-r
    fixedgap=s.distance_to(p)-r if state!='pad contact'else None
    hist.append(dict(case=state,x=x,y=y,z=z,gap=d,tab_gap=fixedgap))
    assert d>=-1e-6 and (fixedgap is None or fixedgap>=-1e-6)
    if state=='pad contact':assert abs(d)<1e-6
  out[name]=hist;print(name,min(u['gap']for u in hist if u['case']!='pad contact'),min(u['gap']for u in hist),flush=True)
  report(HERE/'evidence/native06.json',out)
 return sw
def screen(m,sw):
 j=packed(m,'I06')
 prism={};add(prism,'Prism/MovingFork',sw)
 w=packed(prism,'I06')
 frame,old,_=site()
 g={**frame,**w};out={}
 def chk(name,left,right):
  v=Set(left).cross(Set(right),.05)
  out[name]=v;print(name,v['nearest_pair'],v['nearest_mm'],len(v['flags']),flush=True)
 chk('prism_vs_covered',w,frame)
 chk('prism_vs_idler',w,{n:q for n,q in j.items()if n!='J/Fork'})
 ts,es=tools06();tt=packed(ts,'I06');ee=packed(es,'I06')
 chk('driver',tt,{**g,**select(j,['drop','fixed','belt'])})
 chk('driver_withdraw_except_contact_face',ee,{**g,**{n:q for n,q in select(j,['drop','fixed','belt']).items()if not n.startswith(('J/Block','J/Backstop'))}})
 chk('driver_old_pack',tt,old)
 chk('mounted_vs_robot',select(j,['drop','remove','belt']),frame)
 # Remove rear member first, then the rest of the shaft. Both paths are for a raised stand with the guard installed.
 pull=select(j,['drop']);V=Set(g);P=Set(select(j,['fixed']));body=Set(select(j,['belt']))
 paths=[(0.,0.),(0.,-14.),(20.,-14.),(20.,-65.)];runs=[]
 for index,(a,d) in enumerate(zip(paths,paths[1:])):
  count=int(np.linalg.norm(np.subtract(a,d))/.5)
  for x,z in np.linspace(a,d,count+1)[int(index>0):]:
   # Complete assembled rigid drop group moving together. The cross member can also be detached at two rear screws.
   p=Set(tr(pull,T(x,0,z)));v=p.cross(V,.005);a1=p.cross(P,.005)
   C=math.hypot(G.FRONT_X-XR-x,G.FRONT_Z-ZR-z)
   runs.append([x,z,2*(225.-C),v['nearest_mm'],*v['nearest_pair'],a1['nearest_mm'],*a1['nearest_pair'],v['pairs']+a1['pairs'],v['narrow']+a1['narrow']])
 with (HERE/'evidence/path06.csv').open('w')as fp:
  cw=csv.writer(fp);cw.writerow(['dx','dz','available_belt_length','fixture_and_fork_min','a','b','post_gap','c','d','pairs','narrow']);cw.writerows(runs)
 out['removal']=dict(moves=paths,n=len(runs),pairs=sum(a[-2]for a in runs),narrow=sum(a[-1]for a in runs),
        nearest=min(runs,key=lambda a:a[3]),after_initial_separation=min(runs[1:],key=lambda a:a[6]),min_length=min(a[2]for a in runs),final=runs[-1])
 print(out['removal'],flush=True)
 out['scope']='Continuous nominal vertical sweep with a filled bound of the moving fork including a rear 0.634 mm horizontal range. Slot widths held exactly, partial filling at the blind ends. No actual chain, motor, harness or flexible slack paths. Fixture at zero yaw Pollen-down, legacy hood. The 120 mm shafts, screw exits and rigid group lower-out are solid witnesses only.'
 report(HERE/'evidence/service06.json',out)
 picture({**j,**tt},'I06-bed.png','I06    /    Fixed stop and four-point saddle','Retained idler    •    Shared cross member    •    Four underside tool corridors in blue    •    Chain spacing unresolved',eye=(1.18,-.93,-.87),focus=(20,0,36),span=283.)
 picture({**{n:q for n,q in j.items()if n not in ['J/StationaryYawBase','J/Fork']},**tr(select(j,['fork']),T(0,0,17))},'I06-saddle.png','I06    /    Relieved saddle and stationary tab','Fork raised 17 mm for inspection     •     Four original bores remain     •     Lift drive omitted',eye=(.83,-1.26,1.8),focus=(2.,0.,48.),span=118.)
if __name__=='__main__':
 m=assembly06();screen(m,native(m))

