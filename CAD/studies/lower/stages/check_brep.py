from pathlib import Path
import json,build123d as b
P=Path(__file__).parent
J=json.loads((P/'coupon.json').read_text())
for d in J['cases']:
 f=P/f"D35-coupon-{d['mode']}-HOLD.brep"
 g=b.import_brep(str(f))
 bb=g.bounding_box()
 e=[list(bb.min),list(bb.max)]
 print(d['mode'],len(g.solids()),d['rail_volume'],e,max(abs(x-y)for a,c in zip(e,d['bounds'])for x,y in zip(a,c)),flush=True)
