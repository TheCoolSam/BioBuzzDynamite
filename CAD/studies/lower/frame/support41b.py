"""Candidate D40 guide shafts bolted to K04B, with a split clamp and one cantilevered shaft end.
Routing and keepout only: exact collision for frozen triangle fixtures, conservative blank CAD shapes,
ground, shafts, balls, shaft housings; no test load or chassis holes changed.
"""
from gear_flat34 import *
from pathlib import Path
U=Path(__file__).parent
v=updated(base())
prof=json.loads(Path('/opt/ragnar-workbench/staging/ragnar_9225_dec13/k04replay/K04B/K04B_profiles.json').read_text())
old=np.array(prof['Inner']['holes']);old[:,:2]+=[-146,14]
cases={
 'R_front':(-1,233,64.,-20.), 'L_rear59':(1,59,56.,-20.), 'L_rear61':(1,61,56.,-20.), 'L_rear59_taller':(1,59,52.,-20.),
}
def prism(p,q,w=8.,height=7.5):
 p=np.array(p);q=np.array(q)
 z=q-p;l=np.linalg.norm(z);z/=l
 x=np.cross([1.,0,0],z);x/=np.linalg.norm(x);y=np.cross(z,x);m=np.column_stack((x,y,z))
 c=(p+q)/2;sz=np.array([height,w,l]);rr=(abs(m)@sz)/2
 return fcl.CollisionObject(fcl.Box(*sz),fcl.Transform(m,c)),np.array([c-rr,c+rr])
def cframe(z,y):return np.array([z[0],y,z[1]])
def shaft_dim(r,s,x,ax,nr):
 k=-s*N;a=s*M
 p=np.array([x,0.,r+7])+s*(r+16.-7.2)*N+ax*a+nr*k
 return p
def determine():
 rr=RADII['Pollen'];rn=RADII['Nectar']
 radii=[rr,rn];report_all={}
 for ident,(s,x,ax,nr) in cases.items():
  sdict={}
  for tag,r in RADII.items():
   obj=scene(v,tag);sdict[tag]=atlas({n:g for n,g in obj.items() if n.startswith(('K/','Y/','P/'))},[x-47,-137,4],[x+47,137,139])
  points=[shaft_dim(r,s,x,ax,nr)for r in radii]
  p,q=points;dd=q-p;L=np.linalg.norm(dd);d=dd/L
  # Add 12 mm past each housing center: 6 for housing half-length, plus retention.
  f0=p-12*d; f1=q+12*d
  saved=[];blocked={}
  def keep(ok,name):
   if not ok:blocked[name]=blocked.get(name,0)+1
   return ok
  for tip,tip_dist,br in itertools.product([1], (10.25,11.,12.), (5.25,5.9)):
   e=q+tip_dist*d
   # Fixed split collar and supporting tangential web; no closed jam against moving housing.
   b=e
   boss=cyl(b,d,br,4.5)
   headtool=cyl(b+(1 if tip else -1)*15*d,d,3.75,20.)
   if min(score(boss,a)[0]for a in sdict.values())<2.:
    blocked[f'boss-end-{tip}/{tip_dist}/{br}']={tag:score(boss,a)for tag,a in sdict.items()};continue
   tray=sdict
   for cx,z,mode in itertools.product(x+np.arange(-30.,30.1,5.),np.arange(25.,101.,5.),('vertical','alongX')):
    if z<19 or z>99:continue
    bg=[[cx,z-7],[cx,z+7]] if mode=='vertical' else [[cx-7,z],[cx+7,z]]
    lig=min(float(np.linalg.norm(np.array(P)-old[:,:2],axis=1).min())for P in bg)
    lig_actual=min(float(np.min(np.linalg.norm(np.array(P)-old[:,:2],axis=1)-old[:,2]/2.-2.2))for P in bg)
    if lig_actual<3.5:continue
    # No drilled profile effects above simplified boundary or within 8mm of existing outline.
    if min(P[1]for P in bg)<22 or max(P[1]for P in bg)>97:continue
    home=np.array([cx,s*128.4,z]);sj=home.copy();sj[1]=s*125.8
    feet=box(np.array([cx,s*130.15,z]),[24.,3.6,11.]if mode=='alongX'else[11.,3.6,24.])
    # Existing inner plate face is y±132. The plate is excluded from clearance only for flange/bolt seat.
    land={tag:[a for a in obs if a[0] not in ('K/Inner_L','K/Inner_R')] for tag,obs in tray.items()}
    if min(score(feet,a)[0]for a in land.values())<2.:continue
    # Both bolt tool axes on the inboard face; this is an approach proxy, not proof of exterior driver access.
    tools=[cyl(cframe(P,s*118),[0.,1.,0.],4.2,18.)for P in bg]
    if min(score(a,f)[0]for a in tools for f in land.values())<2.:continue
    if (sj-b)@np.array([0.,s,0.])<3.:continue
    for dw,dz in ((0.,0.),(10.,0.),(-10.,0.),(0.,10.),(0.,-10.)):
     mid=(b+sj)/2+[dw,0,dz]
     # The route is split into two straight mitered structural ribs, width >=9 mm in X.
     links=[prism(b,mid),prism(mid,sj)]
     names=[]
     for a in links:
      names.extend(score(a,f)for f in tray.values())
     worst=min(names)
     if not keep(worst[0]>=2.,'link'):continue
     # Ball path near the full X-extents of bracket; hard box vs sphere never compared on just single cross section.
     valid_ball=99.
     for r in radii:
      for k in np.arange(x-35,x+36,4.):
       ball=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(np.array([k,0.,r+7])))
       valid_ball=min(valid_ball,*(gap(ball,a[0])for a in links))
     if not keep(valid_ball>=2.,'ball'):continue
     cclear=99.
     for u in np.linspace(0.,1.,5):
      c=cyl(p+u*dd,d,6.5,12.)
      cclear=min(cclear,*(gap(c[0],a[0])for a in links))
     if not keep(cclear>=1.5,'own slider'):continue
     saved.append(dict(side=s,tip_dist=tip_dist,boss_radius=br,rod_x=x,rod_P=p.tolist(),rod_N=q.tolist(),anchored_tip=tip,rod_outer=e.tolist(),boss_center=b.tolist(),axis=d.tolist(),span=L,bolt_axes=bg,foot=home.tolist(),style=mode,end=sj.tolist(),route=[b.tolist(),mid.tolist(),sj.tolist()],existing_hole_ligament=lig_actual,fixture=worst,ball=valid_ball,slider=cclear,free_axis_tool=min(score(headtool,f)[0]for f in tray.values())))
  # Closest distance, then lower added foot length. Append only distinct claims in downstream CAD.
  saved.sort(key=lambda a:(-min(a['fixture'][0],a['slider'],3.0),sum(np.linalg.norm(np.array(a['route'][j+1])-a['route'][j])for j in (0,1))))
  report_all[ident]=dict(candidates=saved[:75],count=len(saved),blocked=blocked)
  print(ident,len(saved),'blocked',blocked,'best',saved[:1],flush=True)
 (U/'support41b.json').write_text(json.dumps(report_all,indent=2))
if __name__=='__main__':determine()
