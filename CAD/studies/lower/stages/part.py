from pathlib import Path
import build123d as b
p='/opt/ragnar-workbench/staging/ragnar_native_lower_products/gears/2303-4008-0024 assembly.STEP'
for name,a in [('24T',b.import_step(p)),('1611',b.import_brep('/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache/1611-0514-4008.brep'))]:
 print(name,a.bounding_box(),len(a.solids()))
 for s in a.solids(): print(s.bounding_box(),s.volume)
