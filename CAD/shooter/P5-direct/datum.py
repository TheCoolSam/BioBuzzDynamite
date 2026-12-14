from pathlib import Path
import build123d as b
from cadbank import box,restore
U=Path(__file__).parent
for name,s in [('96',restore('H_000')),('120',b.import_step(str(next(U.glob('*.STEP')))))]:
 print(name,len(s.solids()),box(s).round(5).tolist(),flush=True)
 for piece in s.solids():
  print(box(piece).round(5).tolist(),flush=True)
 b.export_brep(s,str(U/f'Rhino{name}.brep'))
