"""Y06: fifth plate for the am-5039. New isolated study; does not modify Y03, Y04 or Y05.
X0 = yaw, +X intake, +Y left, field at Z0; current wheel centers X−92,+212.
"""
from pathlib import Path
import sys,os,math,json
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ragnar_yaw_dec12/Y04clock'))
from y04 import *
from cad import ycut
SIDE=132.; TH=3.43; UZ=104.57; TOP=UZ+TH; MID=UZ-3.5
SKG='1204-0002-0001'; SKS='2802-0004-0008'; SKR='1109-0024-0264'

Y_REAR=-45.
Y_FRONT=60.
def station(sx):return Y_REAR if sx<0 else Y_FRONT
def assign(sx,sy):
 x=station(sx)
 pose=T(x,SIDE*sy,UZ)*b.Plane(origin=(0,0,0),x_dir=(0,-sy,0),z_dir=(0,0,1)).location*T(0,-3.5,0)
 top=[(x,sy*(SIDE-depth))for depth in (8.,40.)]
 side=[(x,UZ-depth)for depth in (8.,40.)]
 return pose,top,side
TRIM=0.50
def thru(x,y):
 # Fixed +Y wall locates in both axes. −Y wall has transverse clearance only.
 if y>0:return hole(x,y)
 return mv(slots(0,0,2.2,TRIM),T(x,y,0)*Z(90))

def plate06(m):
 # Real through-cut rectangle, radius 7 corners; the notch clears the existing servo, not the race.
 base=soft(-14.,0.,BOTTOM,244.,262.,TH,7.)
 cuts=[hole(0,0,73.)]
 for s in (-1,1):
  for x in two(16.):cuts.append(mv(slots(x,s*32.),m.PN))
  for sx in (-1,1):
   _,up,side=assign(sx,s);cuts.extend([thru(x,y)for x,y in up])
 for k in range(4):cuts+=[hole(*uv(79,45+90*k)),hole(*uv(B_RAD,45+90*k),5.6)]
 for k in two(1):cuts.append(hole(*uv(STOP_R,stopang(k))))
 cuts.append(mv(soft(-153.,0,-40,108.,48.,12,3.),Z(m.delta)))
 xs,ys=uv(B_RAD,135-m.delta)
 cuts.append(mv(box(xs-7.,ys,-34.,14.,11.2,12.),Z(m.delta)))
 whole=base.cut(*cuts)
 assert len(whole.solids())==1
 result=whole.solids()[0]
 if os.getenv('Y06_EDGES'):
  print('corners',[(round(e.center().X,2),round(e.center().Y,2)) for e in result.edges().filter_by(b.Axis.Z) if e.center().X<-43 and e.center().Y>38],flush=True)
 picks=[(-136.,96.82),(-73.96,65.90),(-66.22,74.),(-102.29,131.)]
 es=[e for e in result.edges().filter_by(b.Axis.Z) if any(math.hypot(e.center().X-xx,e.center().Y-yy)<0.05 for xx,yy in picks)]
 assert len(es)==len(picks)
 result=result.fillet(2.5,es)
 return result
class Carrier(Gauge):
 def __init__(self,full_teeth=False):
  super().__init__()
  # The no-contact screens use smooth tip envelopes. False in the call below selects
  # the true herringbone loft passing through the five sections of each half face.
  if full_teeth:
   for key,z in [('YawGear',140),('YawPin',26)]:self.ps[key].part=yawtooth(z,False)
  self.ps['YawBase'].part=plate06(self)
  self.ps['YawBase'].tint='metal'
def wall(sy,drills):
 ref=json.loads(Path(__file__).with_name('inner06.json').read_text());pts=ref['plate']
 sec=sheet(pts,SIDE if sy>0 else -SIDE-TH,TH)
 sec=sec.fillet(4.,sec.edges().filter_by(b.Axis.Y))
 for x,z in drills:assert [x,z,4.4] in ref['drills']
 return sec.cut(*[ycut(x,z,d/2.)for x,z,d in ref['drills']])
def model(full_teeth=False):
 md=Carrier(full_teeth);g=geo(md)
 f=Model.__new__(Model);f.ps={};f.tools={};f.diam=96.
 for name,solid in g.items():
  q=md.ps[name]; f.add(name,solid,q.tint,unit=q.unit,kind='world',sku=q.sku)
 tools={};drills={}
 for sy in (-1,1):
  l=[]
  for sx in (-1,1):
   key='G'+('L' if sy>0 else 'R')+('F' if sx>0 else 'R')
   pose,up,st=assign(sx,sy)
   f.add(key,SKG,'aqua',pose,unit='gusset')
   for i,(x,y) in enumerate(up):
    k=key+'_Top'+str(i)
    f.add(k,SKS,'silver',T(x,y,TOP+2.2),unit='deckbolt')
    tools[k]=(T(x,y,TOP+2.2),key,(x,y,TOP))
   for i,(x,z) in enumerate(st):
    l.append((x,z));k=key+'_Side'+str(i);M=T(x,sy*(SIDE+TH+2.2),z)*X(-90*sy)
    f.add(k,SKS,'silver',M,unit='sidebolt')
    tools[k]=(M,key,(x,sy*(SIDE+TH),z))
  drills[sy]=l
  f.add('Web'+str(sy),wall(sy,l),'guide',unit='web')
 return md,f,tools,drills
def world_solid(m):
 return {k:mv(p.part,p.tr) for k,p in m.ps.items()}
if __name__=='__main__':
 mid,m,t,d=model();s=world_solid(m)
 print(len(m.ps),d)
 for k in ('YawBase','Web1','GLR','GLF','GRR','GRF','GLR_Side0','GLR_Top0','YBridge','StopAnchor-1','DogAnchor'):
  a=s[k];print(k,bounds(a,True).round(5).tolist(),round(a.volume,3),flush=True)
 print('base',s['YawBase'].is_valid,len(s['YawBase'].solids()))
