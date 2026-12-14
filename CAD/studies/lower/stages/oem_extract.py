import build123d as b
from pathlib import Path
base=Path('/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache')
p=base/'3417-4008-0016.brep'
a=b.import_brep(str(p))
print(a.bounding_box(),len(a.solids()))
for s in a.solids():print(s.bounding_box(),round(s.volume,3))
