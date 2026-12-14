"""K05 receiver-interface branch. Retain K04B/T10 truss, supports, hardware and guard drill pattern except the J211-C belt relief.
Cut a fresh right protective plate, never drill or modify existing inventory. All fabrication held.
"""
from rig import *
from collections import defaultdict
right=[(-146.,14.),(266.,14.),(266.,62.8),(207.,110.),(168.,110.),(144.,122.),(-24.,122.),(-49.,102.),(-146.,102.)]
def plane_xz(profile,t=3.43,r=4.,y=0.,holes=()):
 face=bd.Face(bd.Wire.make_polygon([(x,y,z)for x,z in profile],close=True))
 flat=bd.Solid.extrude(face,(0,t,0))
 if r:flat=flat.fillet(r,flat.edges().filter_by(bd.Axis.Y))
 if len(holes):flat=flat.cut(*[bd.Solid.make_cylinder(d/2,t+2,bd.Plane(origin=(x,y-1,z),z_dir=(0,1,0))) for x,z,d in holes])
 assert flat.is_valid and len(flat.solids())==1
 return flat.solids()[0]
def guard(v):
 holes=loadjson(BANK/'K_drills.json')['holes']['Guard']
 kept=[p for p in holes if p[2]<10]
 assert len(kept)==12 and all(d==4.4 for x,z,d in kept)
 part=plane_xz(right,holes=kept)
 old=v['K']['Guard_R'];c=Catalog('G05')
 c.add('Guard_R',part,old['T'],'K05 right guard RH','plate','ground',old['col'],info='3.43 mm aluminum 6061. R4 perimeter. Three old clearance holes fall beyond the new edge.',check=True)
 c.finish()
 report(BANK/'G05_drills.json',dict(profile=right,r=4.,t=3.43,holes=kept,omitted=holes[:3],volume=part.volume))
 return readgroup('G05')['Guard_R']
def updated(v):
 v['K']['Guard_R']=readgroup('G05')['Guard_R'];return v
def occ(q):return mv(restore(q['key']),q['T'])
def intersection(g,h):
 a,b=occ(g),occ(h)
 x=a.intersect(b)
 return (0. if x is None else sum(i.volume for i in x.solids()))
def distance(g,h):return occ(g).distance_to(occ(h))
def screens():
 v=base();d0=scene(v)
 orig=intersection(d0['K/Guard_R'],d0['P/IntakeBelt'])
 print('old guard belt intersection volume',orig,flush=True)
 v['K']['Guard_R']=guard(v)
 d=scene(v);g=d['K/Guard_R'];gb=bound(g);go=obj(g)
 angles=np.unique(np.r_[INTAKEN,np.linspace(INTAKE0,0.,72)])
 # All P fixed-body checks are invariant. FCL nearest triangle distances within 12 mm over swing.
 mind={};p={},{}
 for i,a in enumerate(angles):
  di=scene(v,arm=float(a))
  for n,q in di.items():
   if not n.startswith('P/'):continue
   if i and q['unit']=='fixed':continue
   if sep(gb,bound(q))>12.:continue
   b=gap(go,obj(q));r=mind.get(n,[float('inf')])
   if b<r[0]:mind[n]=[b,a]
  if i%20==0:print('sample',i,sorted(mind.items(),key=lambda t:t[1])[:3],flush=True)
 nearby=sorted(mind.items(),key=lambda t:t[1])
 exact={}
 for n,(a,A)in nearby:
  if a>5:continue
  if 'Vector' in n or 'Spin' in n:continue
  k=scene(v,arm=A)[n]
  exact[n]=[distance(g,k),A] if a>=0 else [intersection(g,k),A,'intersection']
 # K mates and wheel/load separation
 kguard=list(pairs({'guard':g},{n:q for n,q in d.items() if n.startswith('K/')and n!='K/Guard_R'},4))
 other_mates={}
 for tag in ['PK','YK','HY']:
  for n,k,b in loadjson('baseline.json')[tag]:
   if b>=0. or n=='P/IntakeBelt':continue
   if n.startswith(('H/FootDeck','H/Foot_','Y/GL','P/L','P/RTruss1','P/RTruss2')):continue
   other_mates[n+' -> '+k]=intersection(d[n],d[k])
 print('nearby',nearby[:6],flush=True);print('exact',exact,flush=True);print('structure',kguard,flush=True);print('interfaces mm3',other_mates,flush=True)
 report('guard05.json',dict(old_overlap_mm3=orig,angles=angles,minima=mind,exact=exact,other=kguard,interfaces=other_mates))
if __name__=='__main__':screens()

