from fixed46 import *
import build123d as b
from cadbank import mesh,box as BB
U=Path(__file__).parent
stand={}
for tag,r in RADII.items():
 rr=scene(v,tag)
 stand[tag]=atlas({n:g for n,g in rr.items()if n.startswith(('K/','Y/','P/')) and g['unit']!='tower'},[-34,-90,80],[34,90,155])
def calc_hardware(r,s,ax,style):
 _,(hi,lo,y,_)=features(r,16,16,120.,6.5)
 # Long shafts end at paired local bearing cheeks; fast guard is separate.
 W=12. if style=='compact' else 13.25
 zz=(lo+hi)/2
 return dict(
   topBearing=cyl([ax,s*y,hi],[1,0,0],7.5,5.0),
   lowBearing=cyl([ax,s*y,lo],[1,0,0],7.5,5.0),
   topShaft=cyl([0,s*y,hi],[1,0,0],4.66,2*(ax+6.)),
   lowShaft=cyl([0,s*y,lo],[1,0,0],4.66,2*(ax+6.)),
   spine=box([ax,s*(y+5),zz],[3.43,W,31.0]),
   guideHousing=cyl([ax+s*0,s*(y+10),zz-4.],[0,1.,0],5.0,10.))
cand={}
for ax,sty in itertools.product((11.,13.,15.,17.,19.,21.,23.),('compact','wide')):
 out={}
 for tag,r in RADII.items():
  near=3.;block={};own=999.
  for s,sg in itertools.product((-1,1),repeat=2):
   D=calc_hardware(r,s,sg*ax,sty)
   for part,g in D.items():
    w=score(g,stand[tag])
    if w[0]<2:block[f'{s}/{sg}/{part}']=w
    near=min(near,w[0])
    for z in np.arange(94.,153.,2.):
     ball=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(np.array([0.,0,z])))
     own=min(own,gap(ball,g[0]))
  out[tag]=dict(frame=near,ball=own,reject=block)
 cand[f'{ax}/{sty}']=out
 print(ax,sty,out,flush=True)
(U/'fixed50_mount.json').write_text(json.dumps(cand,indent=2))
