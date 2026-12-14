from pathlib import Path
import build123d as b
from cadbank import box
U=Path(__file__).parent
for f in U.glob('*/*'):
 if f.suffix.lower()!='.step':continue
 a=b.import_step(str(f))
 print(f.name, len(a.solids()),box(a).round(5).tolist(),flush=True)
 if len(a.solids())<15:
  for s in a.solids():
   print(round(s.volume,2),box(s).round(5).tolist(),flush=True)
 b.export_brep(a,str(U/f'{f.parent.name}.brep'))
