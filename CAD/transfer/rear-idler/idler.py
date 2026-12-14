"""I01. Grounded rear bed idler, drop-out pillow blocks. CAD only, all parts held.
Frame +X front, +Y left, +Z up. Coordinates in mm. Never edit the source bank.
"""
from stock_probe import *
import build123d as b
import geometry as G,sys,csv,json,hashlib,os
from math import pi,tan
XR,CENTER=G.make_span(530,35.75);ZR=35.75;AY=80.;DX=16.;PLANE=104.57
TOP=PLANE-64.;BOTTOM=TOP-16.;SLOT=14.04;ENDPLAY=.20
HERE=Path(__file__).resolve().parent
def bx(x,y,z,sx,sy,sz):
 return b.Solid.make_box(sx,sy,sz,b.Plane(origin=(x-sx/2,y-sy/2,z-sz/2)))
def cyl(o,n,r,h):
 return b.Solid.make_cylinder(r,h,b.Plane(origin=o,z_dir=n))
def common(a,c):
 x=a.intersect(c)
 return 0. if x is None else sum(s.volume for s in x.solids())
def cup(width=12.,bore=SLOT):
 # Print against the flat flange-face plane. Straight, continuous M4 passages. Bore seat variable for coupon qualification.
 raw=bx(0,0,BOTTOM+8-ZR,46,width,16)
 dome=cyl((0,-width/2,0),(0,1,0),11.,width)
 solid=raw.fuse(dome).clean()
 solid=solid.cut(cyl((0,-width/2-2,0),(0,1,0),bore/2,width+4))
 solid=solid.cut(*[cyl((x,0,-15),(0,0,1),2.2,25)for x in (-DX,DX)]).clean()
 assert len(solid.solids())==1 and solid.is_valid
 return solid
def fork():
 src=(HERE/'reference/grid-link/grid_paddle.py').read_text()
 local={'b':b};exec(src[src.index('def bx('):src.index('parts=[solid]')],local)
 ref=b.Pos(-39.5+8/(2*tan(pi/10)),0,G.HOME)*b.Rot(0,90,0)*local['solid']
 s,start=G.fork(XR,ref)
 return s
@functools.lru_cache(None)
def mount_plate():
 q=rig.scene(updateframe.updated(rig.base()))['Y/YawBase']
 old=mv(restore(q['key']),q['T'])
 holes=[cyl((XR+x,y,102),(0,0,1),2.2,8)for x in (-DX,DX) for y in (-AY,AY)]
 new=old.cut(*holes).clean()
 assert new.is_valid and len(new.solids())==1
 actual=old.volume-new.volume;expected=4*pi*2.2**2*3.43
 assert abs(actual-expected)<1.e-4,(actual,expected)
 return new,actual
def make(plate=True,links=True):
 comp={}
 def add(n,s,transform,sku,key,unit,color):
  comp[n]=dict(master=s,T=transform,s=mv(s,transform),sku=sku,key=key,unit=unit,col=color)
 def o(n,sku,t,unit='drop',col='#a8bac9'):
  add(n,source(sku),t,sku,'v'+sku,unit,col)
 def bolt(n,L,x,y,z,below):
  a=T(x,y,z)@(mat()if below else X(180.))@T(0,0,L)
  o(n,'2800-0004-%04d'%L,a,'remove' if below else 'fixed','#dddcd7')
 if plate:
  s,_=mount_plate()
  add('J/StationaryYawBase',s,mat(),'Y08 plus four 4.4 holes','I01YawBase','fixed','#637b92')
 block=cup()
 shaft=source('2106-4008-1680').solids()[0]
 g=box(shaft).mean(axis=0);M=T(XR,0,ZR)@T(*(-g))
 add('J/REX168',shaft,M,'2106-4008-1680 shaft only','v2106-168-shaft','drop','#b5bfcc')
 # The supplied E-clip is not installed. Two clamp collars straddle the bearings on the inside.
 for h in (-1,1):
  y=h*AY;k='L'if h>0 else 'R'
  add(f'J/Block_{k}',block,T(XR,y,ZR),'I01 support block','I01block','drop','#21bcae')
  for i,dx in enumerate((-DX,DX)):
   x=XR+dx
   o(f'J/Leg_{k}{i}','1145-0008-0064',T(x+4,y,TOP)@Yrot(-90.),'fixed','#919db4')
   bolt(f'J/FixedM4_{k}{i}',10,x,y,PLANE+3.43,False)
   bolt(f'J/ReleaseM4_{k}{i}',22,x,y,BOTTOM,True)
  # Flanges face the center of the robot. Thrust spacer stands against inner race only.
  f=T(XR,0,ZR)@(mat()if h==1 else X(180.))
  flange=AY-6.
  o(f'J/Bearing_{k}','1611-0514-4008',f@T(0,flange+4.,0)@X(180.),col='#c6d2df')
  o(f'J/Spacer_{k}','1522-0010-0020',f@T(0,flange-2.,0),col='#edbb69')
  # OEM 2910 raised boss on local +Y seats on the spacer after float is taken up.
  m=f@T(0,flange-3.-ENDPLAY/2,0)@Yrot(180.)@T(28.8546871511,.5583146409,-18.81853363625)
  o(f'J/Collar_{k}','2910-0920-4008',m,col='#a0a9b7')
  o(f'J/Rear16T_{k}','3417-4008-0016',T(XR,h*G.TRACK,ZR)@X(-90.),col='#7193aa')
  belt=G.belt(XR,ZR,h*G.TRACK)
  add(f'J/Belt_{k}',belt,mat(),'530-5M-9 nominal envelope','I01belt'+k,'belt','#cc934e')
 add('J/Fork',fork(),mat(),'P4 fork unchanged','I01fork','fork','#e1754f')
 if links:
  path=Path(os.environ.get('GRID_BANK','/tmp/ragnar_gridlift'))/'3308-0008-0003.brep'
  if not path.exists():raise FileNotFoundError(path)
  link=b.import_brep(str(path))
  for h in (-1,1):
   add('J/Link_'+str(h),link,T(-39.5+8/(2*tan(pi/10)),18*h,G.HOME)@Yrot(90.),'3308-0008-0003','v3308-0008-0003','fork','#afb8c0')
 return comp
def local(m):
 out=dict(shaft=[XR,ZR],legs=[[XR+x,y,PLANE]for x in (-DX,DX)for y in (-AY,AY)],removed_volume_mm3=mount_plate()[1],pieces=len(m))
 out['elements']={n:dict(sku=v['sku'],unit=v['unit'],key=v['key'],T=v['T'])for n,v in m.items()}
 out['clearances']={}
 for n,k in [('Block_L','Leg_L0'),('Block_L','Bearing_L'),('Block_L','Collar_L'),('Block_L','ReleaseM4_L1'),('Block_L','REX168'),('Rear16T_L','Fork'),('REX168','Fork'),('Bearing_L','Spacer_L'),('Spacer_L','Collar_L')]:
  a,d=[m['J/'+u]['s']for u in(n,k)]
  g=a.distance_to(d);v=common(a,d)if g<1e-5 else 0.
  print(n,k,'gap',g,'overlap',v,flush=True)
  out['clearances'][n+' / '+k]=dict(mm=g,mm3=v)
  report(HERE/'evidence/local01.json',out)
 return out
if __name__=='__main__':
 m=make()
 print(len(m),'parts',mount_plate()[1],flush=True)
 local(m)
