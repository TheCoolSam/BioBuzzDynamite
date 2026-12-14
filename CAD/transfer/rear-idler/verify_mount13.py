"""Check the recorded HOLD result, not a fixture-free CAD rebuild."""
import json
from pathlib import Path
D=Path(__file__).resolve().parent/'evidence'
read=lambda n:json.loads((D/n).read_text())
bridge=read('lower10_bridge.json')
exact=read('lower10_contact.json')
assert len(bridge['motion'])==12 and all(v['checks']['nearest_mm']>=3.99 for v in bridge['motion'])
assert len(exact)==2 and all(len(v)==5 and all(t['new_common_mm3']==0.0 for t in v.values())for v in exact.values())
n=read('mount12_scan.json')['ranked']
assert len(n)==15
r=next(a for a in n if a['x']==-95.5 and a['span']==14.)
assert all(abs(a['removed_mm3']-52.15420796)<1e-5 and a['axis_to_edge']>7.28 for a in r['native_hole'])
m=read('mount13.json')
assert not m['inner_tool']['flags'] and m['inner_tool']['nearest_mm']>2.16
assert m['outer_tool']['flags']
assert not any(a['flags'] for a in m['retraction'] if a['inboard_retraction_mm']<=24)
assert any(a['flags'] for a in m['retraction'] if a['inboard_retraction_mm']>=30)
e=read('mount14-egress.json')['paths']['stand_down']
assert len(e)==44 and all(not x['flags'] for x in e)
assert min(x['nearest_mm'] for x in e)>4.46
r=read('retainer11.json')['shafts']
assert all(x['result']['flags'] for x in r['2106-4008-1920'])
assert r['2106-4008-1680'][0]['result']['nearest_mm']>8.73
print('I10 contacts and I13 local mount evidence checked. No fabrication approval.')
