"""Relieve only the new outer shuttle ties to clear the field-piece sweep. Guide faces unchanged."""
from pathlib import Path
import numpy as np,sys,json,build123d as b
U=Path(__file__).parent
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from cadbank import box as bounds
s=(U/'tie83.py').read_text().split('out={}')[0];w={'__file__':str(U/'tie83.py')};exec(s,w)
G=w['G'];O=w['O'];vec=w['vec'];P=w['arc_strip'](-18,25,105,108,22.,4.);N=w['arc_strip'](-18,25,129,132,-10.,4.)
ribs=G-P-N
def asshape(o):
 if not hasattr(o,'wrapped'):o=b.Compound(children=list(o))
 return o
ribs=asshape(ribs)
orig=ribs.volume
bounds0=bounds(ribs)
cuts=0
for label,radius,sh in [('Pollen',35.56,0.),('Nectar',45.974,28.)]:
 for angle in np.arange(-6.,38.0001,1.):
  x,z=O+(radius+48.-1.55)*vec(angle)
  sphere=b.Pos(x,-sh,z)*b.Sphere(radius+2.1)
  if not (np.maximum(bounds0[0],[x-radius-2.1,-sh-radius-2.1,z-radius-2.1])<=np.minimum(bounds0[1],[x+radius+2.1,-sh+radius+2.1,z+radius+2.1])).all():continue
  a=asshape(ribs-sphere);cuts+=1
  assert a.is_valid
  ribs=a
new=ribs+P+N
new=asshape(new)
o=[]
for tag,d in [('Pollen',0.),('Nectar',28.)]:
 M=b.Pos(0.,d,0.)*new
 p=U/f'R85-{tag}-relief-ties-HOLD.brep'
 b.export_brep(M,str(p))
 Q=b.import_brep(str(p))
 o.append(dict(tag=tag,vol=Q.volume,solids=len(Q.solids()),errors=float(abs(bounds(Q)-bounds(M)).max())))
print('rib loss',orig-ribs.volume,'cuts',cuts,'modes',o,flush=True)
(U/'relief85.json').write_text(json.dumps(dict(original_ribs_volume=orig,remaining_ribs_volume=ribs.volume,rounded_sweep_cuts=cuts,modes=o),indent=2))
