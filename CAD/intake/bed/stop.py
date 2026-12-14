from rig import *
from updateframe import updated
from pathlib import Path
import json
D=Path(__file__).parent
V=updated(base())
q={}
for d in np.arange(-5,50.01,.5):
 s=scene(V,arm=INTAKE0+d)
 q[float(d)]={f'{side} stop {k}':gap(obj(s[f'P/{side}Arm']),obj(s[f'P/{side}Stop{k}'])) for side in ('L','R') for k in (0,1)}
print('stop around nominal', {a:q[a]for a in [-5,-1,-.5,0,.5,1,20,28]})
(D/'stop.json').write_text(json.dumps(q,indent=2))
