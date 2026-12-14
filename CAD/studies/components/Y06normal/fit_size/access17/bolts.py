from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[4]/'ragnar_path_dec13/P10'))
from layout import *
for name in ['2910-0920-4008','3417-4008-0016']:
 sh=get(name);print(name,len(sh.solids()),flush=True)
 for i,q in enumerate(sh.solids()):
  print('body',i,round(q.volume,2),bounds(q,True).round(4).tolist(),flush=True)
  if name.startswith('3417') and i<4:
   for f in q.faces():
    if f.geom_type!=b.GeomType.CYLINDER:continue
    if f.area<.2:continue
    print('   ',round(f.area,2),np.array(list(f.axis_of_rotation.direction)).round(3),np.array(list(f.axis_of_rotation.position)).round(3),round(f.radius,3))
