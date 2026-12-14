"""Generate one integrated plate with sheet tab and two independent clearance bores.
Use actual Y06 plate06 and original datums; no fabricated part release. Actual body remains untouched."""
from pathlib import Path
import sys,json,types
import proto as p
from math import *
import numpy as np
import build123d as b
def main():
 f=p.HERE/'Y06_base_ref.brep'
 if not f.exists():
  sys.path.insert(0,str(p.HERE.parent/'Y06normal'))
  import deck06 as y
  q=types.SimpleNamespace(PN=y.Z(180+y.ANGLE)*y.T(124.5,0,0),delta=y.ANGLE)
  plate=p.move(y.plate06(q),y.T(0,0,140))
  b.export_brep(plate,str(f))
 else:plate=b.import_brep(str(f))
 new=p.modify_fixed_plate(plate)
 b.export_brep(new,str(p.HERE/'plate.brep'))
 print('bounds',p.B(plate),p.B(new),'mm3',plate.volume,new.volume,'increase g',(new.volume-plate.volume)*.00270,flush=True)
 v,f=new.tessellate(.02,.12);v=np.array([tuple(i)for i in v]);np.savez_compressed('plate.npz',v=v,f=np.array(f,dtype=np.int32))
 print('trim',[(p.B(a).round(3)).tolist()for a in p.trims()],flush=True)
 # One full gear-assembly dry interference check for every plate-level component
 a=p.model(False);tab={}
 for n,(ob,*_) in a.items():
  m=p.world(ob);bb=p.B(m)
  if bb[0,2]>108.5 or bb[1,2]<104.:continue
  x=p.common(m,new)
  print(n,bb.round(2),x,flush=True);tab[n]=x
  assert x<.00001
 mn=[]
 for t in np.arange(0,p.TRAVEL+.001,.50):
  x=0.
  for f in ['Rotor','Lid']:
   q=p.move(p.world(a[f][0]),p.T(*(t*p.U)))
   x+=abs(p.common(q,new))
  mn.append(x)
  assert x<.00001
 info=dict(frame='Y06 fixed plate on K03, XY origin at yaw, Z0 tile, mm',original=p.B(plate).round(6).tolist(),updated=p.B(new).round(6).tolist(),added_mass_g=(new.volume-plate.volume)*.00270,unit=p.U.tolist(),C=p.C.tolist(),clamp_slot_centers_xy=[(np.array([*q,0])+p.C)[:2].tolist() for q in p.FOOT],key_slot_starts_xy=[(np.array([*q,0])+p.C)[:2].tolist() for q in p.PIN],tie_xy=p.TIE,intersect=tab,slide=mn)
 Path('sheet.json').write_text(json.dumps(info,indent=1))
if __name__=='__main__':main()
