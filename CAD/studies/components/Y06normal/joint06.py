"""Explicit in-memory H08B × Y06 × K03 assembly using same poses as originals.
Only delta to approved upper baseline: eight FootDeck screws. No feed implied.
"""
from deck06 import *
for d0 in ('ragnar_hood_dec12','ragnar_hood_dec12/H08','ragnar_chassis_dec13/K03'):
 sys.path.insert(0,str(Path(__file__).resolve().parents[2]/d0))
from relief08 import rear_relief,upper,getslide
from exchange06 import matrix
from verify06 import gap
from OCP.gp import gp_Trsf
import chassis as k3
from cable import routes
def where(M):
 t=gp_Trsf();t.SetValues(*np.array(M)[:3].ravel());return b.Location(t)
import copy
from math import radians,atan2,hypot,degrees
def fasten(u):
 # Rotation independent; tr lives in upper coordinates (+16 added by joined()).
 old={}
 for n,p in u.ps.items():
  if not n.startswith('FootDeck_'):continue
  tr,role,to=u.tools[n]
  assert p.sku=='2800-0004-0008' and role=='tower'
  old[n]=copy.copy(p)
  p.sku=SKS;p.part=get(SKS);p.tr=tr*T(0,0,2.2);p.tint='amber'
  p.entry=to+'; fit from below before installing deck to rotating posts'
 assert len(old)==8
 return old
class Joined:
 def __init__(self,stream=False):
  self.upper=rear_relief(upper())
  self.old=fasten(self.upper)
  self.yaw,self.base,self.driver,self.drills=model()
  self.chassis=routes(k3.Chassis(battery=True)) if not stream else None
  self.static={}if not stream else json.loads(Path("static06.json").read_text())
  self.mounts={n:q for n,q in self.base.ps.items() if n.startswith('G') and n not in self.yaw.ps}
  self.slots={n:q for n,q in self.upper.ps.items()if not clear_base(n)}
  self.counts={'K03':(len(self.chassis.parts) if self.chassis is not None else len(self.static)),'Y06':len(self.yaw.ps)+len(self.mounts),'H08B':len(self.slots)}
  print('independent attached items',self.counts,flush=True)
  assert sum(self.counts.values())==679
 def parts(self,slide=0.,pitch=0.,yaw=0.,pick=None):
  # All parts in the same right handed field coordinates. Key collisions prohibited.
  for n,p in (self.chassis.parts.items() if self.chassis is not None else []):
   if not pick or pick('K03',n):yield 'K03',n,p.part,where(p.M)
  for n,q in self.mounts.items():
   if not pick or pick('Y06',n):yield 'Y06',n,q.part,q.tr
  for q,tr in self.yaw.positioned(slide,pitch,yaw):
   if not pick or pick('Y06',q.name):yield 'Y06',q.name,q.part,tr
  for q,tr in self.upper.positioned(slide,pitch,yaw,pick=lambda z:not clear_base(z.name)):
   if not pick or pick('H08B',q.name):yield 'H08B',q.name,q.part,T(0,0,16)*tr
 def solids(self,slide=0.,pitch=0.,yaw=0.,pick=None):
  return {n:mv(p,tr)for _,n,p,tr in self.parts(slide,pitch,yaw,pick)}
def lower_bounds(m):
 # All high/low Z extents are invariant to yaw. Tight native bounds for extrema,
 # loose local corners for elimination, no Monte Carlo assumption.
 basis=np.array([[i,j,k]for i in (0,1)for j in (0,1)for k in (0,1)])
 q0={};qs={};zslots=m.static.copy(); exact={}
 for mod,n,p,t in m.parts():
  if n in q0:raise KeyError(n)
  B=bounds(p);q0[n]=np.where(basis,B[0],B[1]);qs[n]=mod
  # native static lower pieces, excluding all elements rotating WITH the upper platform
  if mod!='H08B' and not (mod=='Y06' and n in m.yaw.ps and m.yaw.ps[n].unit=='tower'):
   zslots[n]=bounds(mv(p,t))[1,2]
 print('highest fixed boxes',sorted((v,n)for n,v in zslots.items())[-5:],flush=True)
 head=min(999,max(zslots.values()));assert abs(head-147.)<.01
 def exact_bb(n,p,t):
  # reuse bounds when pose repeats
  id0=n+str(matrix(t).round(6).tolist())
  if id0 not in exact:exact[id0]=bounds(mv(p,t),True)
  return exact[id0]
 rows=[]
 for pitch in (0.,-20.,20.,-22.,22.):
  for s in (0.,getslide(91.948),37.5,-2.,40.):
   bl={};real={}
   for mod,n,p,t in m.parts(s,pitch,0.,pick=lambda mod,n: mod=='H08B'):
    A=matrix(t);z=q0[n]@A[2,:3]+A[2,3]
    bl[n]=(z.min(),z.max());real[n]=(p,t)
   assert len(real)==m.counts['H08B']
   bottom,top,witness=999.,0.,999.
   kh,kl,kw='','',''
   for n in sorted(real,key=lambda n:bl[n][0]):
    if bl[n][0]>witness+1.e-4:break
    v=exact_bb(n,*real[n])[0,2]
    if v<bottom:bottom,kl=v,n
    if n.startswith('FootDeck_'):continue
    if v<witness:witness,kw=v,n
   for n in sorted(real,key=lambda n:-bl[n][1]):
    if bl[n][1]<top-.0001:break
    v=exact_bb(n,*real[n])[1,2]
    if v>top:top,kh=v,n
   shoes=min(exact_bb(k,*real[k])[0,2]for k in real if k.startswith(('Front_shoe','Rear_shoe')))
   row=dict(pitch=pitch,slide=round(s,6),lowest=[kl,round(bottom,5)],nearest_non_button=[kw,round(witness,5)],shoe_floor=round(shoes,5),highest=[kh,round(top,5)],vertical_gap=round(bottom-head,4))
   print('position',row,flush=True);rows.append(row)
 return rows
def feet(m):
 # Full imperial/OEM geometry. Directly rule out seat or tool interference where it is checked.
 r={};q=m.upper; ss=m.solids(pick=lambda group,n: n.startswith(('Foot','Deck','YawGear','YawPin','YawBolt','OuterPost','YHubBolt')))
 fixed={n:bounds(p)for n,p in ss.items() if n.startswith(('Foot','Deck','YawGear','YawPin','YawBolt','OuterPost','YHubBolt'))}
 deck0=ss['Deck']
 for n,org in m.old.items():
  M,u,tar=q.tools[n];M=T(0,0,16)*M
  x,y,z=M.position
  base=ss[n];B=bounds(base,True);O=bounds(mv(org.part,T(0,0,16)*org.tr),True)
  assert abs(B[1,2]-O[1,2])<.0001 and abs(B[0,2]-149.8)<.0001
  through=vc(x,y,z,2.19,3.43)
  core=vc(x,y,z+3.43,1.4,4.57)
  head=vc(x,y,z,3.80,3.43).cut(vc(x,y,z,2.20,3.43))
  driver=vc(x,y,z-2.2-110.,3.85,110.)
  early={};late={}
  for k,w in fixed.items():
   if k==n or gap(bounds(driver),w)>.001:continue
   hit=common(driver,ss[k])
   if hit>1e-5:
    if k.startswith(('Foot','Deck')):early[k]=round(hit,5)
    else:late[k]=round(hit,5)
  r[n]=dict(center=[x,y,z],orig_bot=round(O[0,2],5),new_bot=round(B[0,2],5),entry=round(B[1,2]-z-3.43,5),
    web_hole_gauge_D4p38=round(common(through,deck0),6),web_head_supported_fraction=round(common(head,deck0)/head.volume,6),
    bracket_pilot_gauge_D2p8=round(common(core,ss[tar]),6),head_to_plate=round(common(base,deck0),6),
    bare_assembly_driver=early,late_assembly_envelope=late,
    ring_pad_radial_lower_bound=round(hypot(x,y)-3.8-100.05,5))
  print(n,r[n],flush=True)
 # accessible above platform for ring fastening, after fitting four gussets to the rotating deck but before support webs
 access={}
 for k in range(4):
  x,y=uv(94.75,45+k*90);tool=vc(x,y,159.43,3.85,110.)
  bad={}
  for key,sh in ss.items():
   if not key.startswith('Foot_'):continue
   if gap(bounds(tool),fixed[key])<.001:
    r0=common(sh,tool)
    if r0>1e-5:bad[key]=round(r0,5)
  access[str(k)]=bad
 # Demonstrate pinion crossing on a true solid envelope outside its central bore at one physically attainable yaw.
 center=180.+ANGLE
 out={}
 for n,v in r.items():
  x,y,z=v['center'];phi=degrees(atan2(y,x))
  # pinion offsets with pinion center 124.5 and 15 mm representative radial material.
  if n!='FootDeck_R_0_40':continue
  phi2=center+degrees(math.asin(15/hypot(x,y)))-phi
  assert -145<phi2<145
  new=m.solids(yaw=phi2,pick=lambda g,k:k in ('YawPin',n));old=mv(m.old[n].part,Z(phi2)*T(0,0,16)*m.old[n].tr)
  values={'state':n,'yaw':round(phi2,5),'old_to_tip':round(dist(new['YawPin'],old),4),'new_to_tip':round(dist(new['YawPin'],new[n]),4)}
  print('cross',values,flush=True);out.update(values)
 return dict(feet=r,tower_drivers=access,crossing=out)
def run():
 m=Joined(stream=True);z=lower_bounds(m)
 Path('height.json').write_text(json.dumps(dict(counts=m.counts,poses=z),indent=1))
 v=feet(m);Path('foot.json').write_text(json.dumps(v,indent=1))
if __name__=='__main__':run()
