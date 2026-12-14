"""I07. Two stock 64 mm threaded beams separate the rising chain lanes while preserving all four P4 bolt axes."""
from bed06 import *
from math import degrees,asin
LX=-31.5;LY=50.;LZ=37.;HZ=181.;GX=LX+PITCH;B0=GX+5.;XROOT=-39.5+APOT+5.
def phase(rise):
 # Equal 10T, 144 centers. Two tangency pins are on the same chord. At top/bottom of the interval the active straight pin changes.
 d=(rise+4.)%8.-4.
 a=asin(d/PITCH);k=round((rise-d)/8.)
 return sqrt(PITCH**2-d*d)-PITCH,degrees(a)+36*k
def fork07():
 f=fork06()
 # Widen the existing tapped landing within the old root footprint toward the beams.
 for h in (-1,1):
  y=17*h
  f=f.fuse(boundsbox([XROOT+3.,y-12.,34.5],[B0,y+12.,47.5]))
  f=f.cut(boundsbox([B0,38*h-32.3,30.],[B0+8.25,38*h+32.3,45.12]))
  for u in [10.,26.]:
   f=f.cut(cyl((XROOT-1,h*u,41.),(1,0,0),2.20,16))
 f=f.clean()
 assert f.is_valid and len(f.solids())==1
 return f.solids()[0]
def sourcecomp(d,n,k,t,u,col):
 s=source(k);d[n]=dict(master=s,T=t,s=mv(s,t),sku=k,key='v'+k,unit=u,col=col)
def carrier():
 d={};f=fork07();add(d,'J/Fork',f,'fork','#ee854e');d['J/Fork']['sku']='P4 wide-lane saddle I07'
 for h in [-1,1]:
  a=T(B0+4.,6*h,41.)@Z(h*90.)@T(0.,0.,-4)
  sourcecomp(d,'Lift/Beam'+str(h),'1145-0008-0064',a,'beam','#95abbd')
  loadcomp(d,'Lift/Grid'+str(h),T(GX,h*LY,41.)@Yrot(90.),'grid','3308-0008-0003','grid','#a5b4c6')
  for idx,y in enumerate([10.,26.,42.,58.]):
   grid=idx>=2;L=8 if grid else 14
   k='2802-0004-0008'if grid else '2800-0004-0014'
   x=B0-.74 if grid else XROOT
   sourcecomp(d,'Lift/'+('Tab'if grid else 'Root')+str(int(h*y)),k,T(x,h*y,41.)@Yrot(90.)@T(0,0,L),'tabfix'if grid else 'forkfix','#f8cc6f')
 return d
def loops(rise=0.,sx=LX,sy=LY,include_wheels=True):
 dx,ang=phase(rise);q={};rem=(rise+4.)%8.-4.
 for h in (-1,1):
  for side in (-1,1):
   z0=41.+side*rem
   for i in range(18):
    z=z0+8*i
    if side==1 and abs(z-rise-41)<.001:continue
    # Straight links reference the moving Grid-Link, not the donor accessory length.
    ind=round((z-41.-side*rise)/8.)
    if side==-1:ind+=1
    k='inner'if ind%2 else 'outer'
    t=T(sx+side*(PITCH+dx),h*sy,z)@Yrot(90*side)
    loadcomp(q,f'Link/{h}/{side}/{i}',t,k)
  # Five links at each end. Pin points are computed on the actual 10T pitch radius.
  for u,z in [(-1,LZ),(1,HZ)]:
   a=math.radians(ang%36)
   if a>=math.pi/10:a-=math.pi/5
   for i in range(5):
    mid=a+u*(i+.5)*pi/5.
    t=T(sx+APOT*cos(mid),h*sy,z+APOT*sin(mid))@Yrot(90.-degrees(mid))
    ind=18+round((z0-41.+rise)/8.)+i if u==1 else 41+round((z0-41.+rise)/8.)+i
    k='inner' if ind%2 else 'outer'
    loadcomp(q,f'Curve/{h}/{u}/{i}',t,k)
 if include_wheels:q.update(wheels(sx,sy,-ang))
 return q
def compare():
 d=carrier();j=packed(d,'I07')
 lo=loops();p=packed(lo,'I07')
 t=assembly06();t.pop('J/Fork');base=packed(t,'I06')
 out=dict(axis=[LX,LY,LZ,HZ],front_pin_x=GX,beam_rear=B0,root_face=XROOT,locations={n:dict(sku=v['sku'],T=v['T'])for n,v in d.items()})
 f=d['J/Fork']['s']
 out['bore_common']={str(y):common(f,cyl((XROOT-1,y,41.),(1,0,0),2.2,16.))for y in [-26.,-10.,10.,26.]}
 print('bores',out['bore_common'],B0,XROOT,'material span',B0-XROOT,flush=True)
 def chk(n,u,v,tol=.01):
  r=Set(u).cross(Set(v),tol);out[n]=r
  print(n,r['nearest_mm'],r['nearest_pair'],'hits',len(r['flags']),r['flags'][:6],flush=True)
  report(HERE/'evidence/lift07.json',out)
 a=select(j,['fork','forkfix','beam','tabfix']);w=select(p,['wheel'])
 chk('low_supported_bed',j,base)
 chk('low_vs_teeth_all_hardware',a,w)
 chk('moving_vs_straight_and_curve',a,select(p,['chain']))
 chk('rolling_vs_bed',p,base)
 chk('bolts_vs_other_chain',select(j,['tabfix','forkfix']),select(p,['chain']))
 chk('center_vs_beams',select(j,['fork']),select(j,['beam']))
 profile=[]
 for nm,r in rig.RADII.items():
  g=BallSet({**p,**select(j,['beam','forkfix','grid','tabfix'])})
  for y in [-1.,0.,1.]:
   path=[np.array([x,y,Zbed(r,x,y)])for x in np.arange(36.,-.01,-.5)]
   path.extend(np.array([0.,y,z])for z in np.arange(Zbed(r,0.,y),low(0.,y,r)+135.,.5))
   cases=[(*g.gap(c,r),c)for c in path];v=min(cases,key=lambda t:t[0])
   profile.append(dict(name=nm,y=y,min=v,stations=len(path),pairs=len(path)*len(g.n),narrow=sum(k[3]for k in cases)))
   print(nm,y,v[:2],v[-1],flush=True)
 out['fixed_lane_phase_screen']=profile
 # Yaw throat only through Z155.43. No motor, top shaft, guides or collar claims.
 v=site()[0];fr={n:h for n,h in v.items()if not n.startswith('H/')}
 chk('chain_vs_frame',p,fr)
 chk('low_carriage_vs_frame',j,fr)
 chk('high_carriage_vs_frame',tr(j,T(phase(135.)[0],0,135.)),fr)
 out['scope']='First packaging check. Chain wrap phase and physical alignment under investigation. One frozen chain phase for vertical clearance. No shaft selection, bearings, supports, wiring, launch or loaded feed. No release.'
 report(HERE/'evidence/lift07.json',out)
 picture({**j,**p,**{n:q for n,q in base.items()if 'StationaryYawBase'not in n}},'I07-lanes.png','I07    /    Outboard 05B chains on stock beams','Both 64 mm beams mount through the existing fork holes     •     Shafts, stops and drive still required',eye=(1.53,-.89,.78),focus=(0,0,100),span=255.)
 picture({**j,**{n:q for n,q in p.items()if rig.bound(q)[0,2]<75}},'I07-carrier.png','I07    /    Threaded cross beams','Four M4 holes on the original axes     •     Four screws into stock Grid-Links     •     Nominal placement only',eye=(-1.40,-.46,1.10),focus=(-14,0,42),span=151.)
if __name__=='__main__':compare()

