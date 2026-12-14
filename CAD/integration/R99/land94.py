"""R94b deck-backed R93 saddle. The initial R93 keeper, its seats, and OEM threads are unchanged.
Only the rotating 3.43 mm sheet gains a tab. All hardware downloaded in the Astra stock manifest.
"""
from pathlib import Path
from cadbank import *
import build123d as b
from rig import base,scene,coords,bound
from updateframe import updated
from probe94 import src
D=Path(__file__).resolve().parent
X0=-61.;Z0=301.;Y0=32.;T0=3.43;FLOOR=155.43
GX=-65.;GYS=(108.,120.);XS=(-57.,-33.)
kx=(X0-10.5,X0+10.5)
def bx(x,y,z,w,l,h):return b.Solid.make_box(w,l,h,b.Plane(origin=(x-w/2,y-l/2,z-h/2)))
def cyl(p,n,r,l):return b.Solid.make_cylinder(r,l,b.Plane(origin=p,z_dir=n))
def common(a,t):
 x=a.intersect(t)
 if x is None:return 0.
 return sum(v.volume for v in x.solids())
def held(s):return s.solids()[0] if len(s.solids())==1 and s.is_valid else None
@functools.lru_cache(None)
def oem(sku):
 return src(sku)
def orig():
 d=scene(updated(base()))
 return d,mv(restore(d['Y/Deck']['key']),d['Y/Deck']['T'])
def plate(deck):
 # Preserve every rotating-deck hole and the central aperture. The new extension starts inside the annulus.
 p=bx(-47.5,99.5,153.715,55.,55.,3.43)
 p=p.fillet(5.,p.edges().filter_by(b.Axis.Z))
 # Material union does not fill any bolt holes or bore.
 tab=deck.fuse(p).clean()
 tab=tab.cut(*[cyl((x,y,151),(0,0,1),2.2,6)for x in XS for y in GYS]).clean()
 assert held(tab)
 return tab
def web():
 # One side blade standing on rotor top, two M4 clearances for rail and four for upright stock angles.
 pts=[(66.,295.),(66.,307.),(68.,309.),(101.,309.),(127.,246.),(127.,FLOOR),(98.,FLOOR),(98.,205.),(77.,266.),(72.,290.)]
 s=b.Solid.extrude(b.Face(b.Wire.make_polygon([(GX-T0,y,z)for y,z in pts],close=True)),(T0,0,0))
 holes=[(78.,301.),(94.,301.)]+[(y,FLOOR+dz)for y in GYS for dz in (16.,40.)]
 s=s.cut(*[cyl((GX-5,y,z),(1,0,0),2.2,8.)for y,z in holes])
 assert held(s)
 return s
def stop():
 s=bx(X0,26.-T0/2,301,14,T0,12)
 s=s.fillet(2.,s.edges().filter_by(b.Axis.Y))
 return s.cut(cyl((X0,20.,301),(0,1,0),2.2,10.))
def start(move=0):
 from localorigin import original93
 a,c=original93()
 return (b.Pos(0,move,0)*a,b.Pos(0,move,0)*c)
def records(move=0.,frame=True):
 M={}
 def add(n,s,sku,unit='land',color='#70a9c4',A=None):
  if A is None:A=mat()
  M[n]=dict(s=mv(s,A),master=s,A=A,sku=sku,unit=unit,col=color)
 def bolt(n,L,seat,axis,button=False,unit='land'):
  # OEM M4 local +Z runs from z=-L at the bearing face to z=0 at the screw tip.
  sku=('2802' if button else '2800')+f'-0004-{L:04d}'
  add(n,oem(sku),sku,unit,'#c1cedb',T(*seat)@axis@(X(180)@T(0,0,2.2) if button else T(0,0,L)))
 for n,s in zip(('Guide','Keeper'),start(move)):
  add(n,s,'R93 movable '+n,'slide','#29b2ae'if n=='Guide'else '#f6ad46')
 for i,x in enumerate(kx):
  y=Y0+move
  bolt('CapBolt'+str(i),22,(x,y,Z0+7.15),X(180),False,'slide')
  add('CapNut'+str(i),oem('2812-0004-0007'),'2812-0004-0007','slide','#8c9bad',T(x,y,Z0-8.80)@X(-90))
 add('Rail',oem('1145-0010-0080'),'1145-0010-0080','land','#b6cfde',T(X0,26.,Z0-4.)@Z(90))
 add('Stop',stop(),'R94 front stop','land','#ffa458')
 bolt('StopBolt',8,(X0,26.-T0,Z0),X(-90))
 add('Web',web(),'R94 positive Y blade','land','#507d98')
 for i,y in enumerate((78.,94.)):bolt('RailBolt'+str(i),10,(GX-T0,y,Z0),Yrot(90))
 if frame:
  _,deck=orig()
  add('Deck',plate(deck),'R94 deck tab','land','#496177')
  for i,y in enumerate(GYS):
   add('Angle'+str(i),oem('1204-0002-0001'),'1204-0002-0001','land','#aaaebb',T(GX,y+3.5,FLOOR)@X(180))
   for j,dz in enumerate((16.,40.)):bolt(f'WebBolt{i}_{j}',8,(GX-T0,y,FLOOR+dz),Yrot(90))
   for j,x in enumerate(XS):bolt(f'DeckBolt{i}_{j}',8,(x,y,152.),mat(),True)
 return M
def tools(move):
 for i,x in enumerate(kx):
  y=Y0+move
  yield 'hex'+str(i),cyl((x,y,312.15),(0,0,1),3.85,125.)
  yield 'nut'+str(i),cyl((x,y,287.35),(0,0,-1),5.25,65.)
def trial():
 # Native Boolean intersections for all local clearance-critical combinations.
 data={}
 M=records();print('entries',len(M),flush=True)
 for n,q in M.items():
  if n in ('Rail','Angle0','Angle1'):continue
  print(n,box(q['s']).round(3).tolist(),flush=True)
 for shift in (0.,14.,28.):
  m=records(shift,False);log=[]
  for i in (0,1):
   for a in ('CapNut','CapBolt'):
    for z in ('Guide','Keeper'):
     k=a+str(i);s=m[k]['s'];h=m[z]['s']
     if a=='CapNut'and z=='Keeper':continue
     u=common(s,h);log.append([k,z,u])
  for n,h in tools(shift):
   for k in ['Guide','Keeper','Web','Stop']:
    s=m[k]['s'];d=h.distance_to(s);log.append([n,k,common(h,s)if d<.00001 else 0.,d])
  for k in ('Stop','Web'):
   for j in ('Guide','Keeper'):
    s=m[k]['s'];h=m[j]['s'];d=h.distance_to(s);log.append([k,j,common(s,h)if d<.00001 else 0.,d])
  data[str(shift)]=log
  print('SHIFT',shift,'FAIL',[x for x in log if x[2]>.001],flush=True)
 report(D/'trial94.json',data)
if __name__=='__main__':trial()

