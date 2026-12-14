import json
from pathlib import Path
import build123d as b
d=Path(__file__).parent
for row in json.load(open(d/'coupon.json'))['cases']:
 a=b.import_brep(str(d/f"D35-coupon-{row['mode']}-HOLD.brep"))
 solids=a.solids(); vols=[round(s.volume,6) for s in solids]
 hits=sum(abs(v-row['rail_volume'])<.00001 for v in vols)
 print(row['mode'],len(solids),hits,flush=True)
 assert len(solids)==row['solids'] and hits==4
