from pathlib import Path
import build123d as b
root=Path('/opt/ragnar-workbench/ragnar_native_upper_dec13')
a=b.import_step(str(root/'3418-0006-0008.STEP'))
for s in a.solids():
 print(s.bounding_box(),s.volume)
