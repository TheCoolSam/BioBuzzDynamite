from pathlib import Path
import build123d as b
p=Path(__file__).parent
for n in ('Pollen','Nectar'):
 a=b.import_brep(str(p/f'R62-{n}-mixed-pairs-HOLD.brep'))
 nn=len(a.solids());assert nn>=80,(n,nn)
 print(n,nn,flush=True)
