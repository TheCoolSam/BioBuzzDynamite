import build123d as b,numpy as np,json,math
from pathlib import Path
D=Path(__file__).resolve().parent
def cyl(c,a,r,w):return b.Plane(origin=c,z_dir=a).location*b.Cylinder(r,w)
ps=[]
for z,n,a in [(130,(1,0,0),(0,1,0)),(175,(0,1,0),(1,0,0))]:
 for s in [-1,1]:
  c=(s*57*n[0],s*57*n[1],z)
  tire=cyl(c,a,24,16)-cyl(c,a,6.5,18);tire.color=b.Color('#e2a657')
  axle=cyl(c,a,4.66,48);axle.color=b.Color('#68c4c7')
  ps += [tire,axle]
ring=b.Pos(0,0,153.715)*(b.Cylinder(101.6,3.43)-b.Cylinder(72.5,5))
ring.color=b.Color('#485b70',.55)
ps.append(ring)
for tag,r in [('Pollen',35.56),('Nectar',45.974)]:
 ball=b.Pos(0,0,152.5)*b.Sphere(r); ball.color=b.Color('#a589e2',.45)
 whole=b.Compound(children=ps+[ball])
 f=D/f'R-Roller-{tag}-ENVELOPE-HOLD.step'
 b.export_step(whole,str(f)); assert len(b.import_step(str(f)).solids())==10
b.export_brep(b.Compound(children=ps),str(D/'R-Roller-roller-and-deck-envelope-HOLD.brep'))
values={}
for wheel in (16,24,36):
 c=wheel+33; r=35.56
 window=2*math.sqrt((r+wheel)**2-c*c)
 rise=math.sqrt(max(0,wheel**2-(72.5-c)**2))
 values[str(2*wheel)]={'window':window,'spacing45_gap':45-window,'deck_spacing_nominal_for_tires_only':3.43+2*rise if rise else None}
(D/'analytic.json').write_text(json.dumps(values,indent=2));print(values)
