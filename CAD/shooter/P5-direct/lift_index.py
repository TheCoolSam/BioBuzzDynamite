"""Size-specific stop-height estimates on a fixed stator lift. Does not reopen or actuate hood to insert a ball."""
import json, math
from pathlib import Path
D=Path(__file__).parent;res=[]
for diameter,x in [(96,90.),(96,78.),(96,76.),(96,74.),(120,90.),(120,87.)]:
 paths=[]
 for mode,r in [('Pollen',35.56),('Nectar-nominal',45.72),('Nectar-field',45.974)]:
  s=[]
  for sq in (0.,1.,2.,3.,4.):
   m=(diameter/2+r-sq)**2-x*x
   z=248.-math.sqrt(m) if m>=0 else None
   h=z-r-6.50 if z is not None else None
   s.append(dict(radial_overlap_mm=sq,ball_Z=z,paddle_ref_Z=h,reachable_by_P4_top=(h is not None and h<=176. and h>=41.)))
  paths.append(dict(mode=mode,nominal_intercept=s))
 res.append(dict(diameter_mm=diameter,axle_X=x,paths=paths))
(D/'lift_index.json').write_text(json.dumps(res,indent=2))
for d in res:
 for p in d['paths']:
  i=p['nominal_intercept'][2]
  print(d['diameter_mm'],d['axle_X'],p['mode'],i)
