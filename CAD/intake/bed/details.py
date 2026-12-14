import json,numpy as np,build123d as b
from pathlib import Path
from rig import *
from updateframe import updated
D=Path(__file__).parent
r98=json.loads(Path('/opt/ragnar-workbench/staging/ragnar_r94_astra/state98.json').read_text())['mesh_pollen_start']
old=np.array(r98['minmax'])
c=b.import_brep(str(D/'Intake-Bed-HOLD.brep'))
bbx=c.bounding_box()
lim=[[bbx.min.X,bbx.min.Y,bbx.min.Z],[bbx.max.X,bbx.max.Y,bbx.max.Z]]
m=np.array([np.minimum(old[0],lim[0]),np.maximum(old[1],lim[1])])
s=scene(updated(base()))
def stop(a):
 p=scene(updated(base()),arm=INTAKE0+a)
 return gap(obj(p['P/LArm']),obj(p['P/LStop1']))
low,high=34.,35.
for _ in range(15):
 a=(low+high)/2
 if stop(a)>0:low=a
 else:high=a
cap=dict(upper_stop_edge_relative_degrees=[low,high],pickup_axis_Z_at_edge=136+82.5*np.sin(np.radians(INTAKE0+low)),candidate_bed_bounding=lim,unchanged_r98_plus_only_bed_mm=(m[1]-m[0]).tolist(),scope='Known bounds of R98 overlaid with unmounted bed before paddle, hood or other replacement; no fabrication check')
(D/'details.json').write_text(json.dumps(cap,indent=2));print(cap)
