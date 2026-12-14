"""Offline check of the published I21 record, not a full-assembly CAD rebuild."""
from pathlib import Path
import json
D=Path(__file__).resolve().parent/'evidence'
rd=lambda name:json.loads((D/name).read_text())
q=rd('guide17_relief.json')
assert q['valid'] and len(q['result_volumes'])==1
assert q['seat_box_retention_mm3'][0]==q['seat_box_retention_mm3'][1]
assert all(x['ball_overlap_mm3']==0 and x['gap_mm']>.9 for x in q['native_ball_witnesses'])
d=rd('handoff16_native.json')['witnesses']
assert min(x['solid_overlap_mm3'] for rows in d.values() for x in rows)>760
a=rd('handoff21-23.json')['modes']
assert {k:len(r) for k,r in a.items()}=={'Pollen':5,'Nectar':5}
for name,rows in a.items():
 assert min(r['results']['any_except_Rhino']['min']['mm'] for r in rows)>.89
 assert all(r['ref_rhino']==['H/Rhino_L','H/Rhino_R'] and not r['results']['any_except_Rhino']['negative'] for r in rows)
assert sum(z['results']['any_except_Rhino']['n'] for r in a.values() for z in r)==61425
print('I21 hard-body handoff evidence checked. No fabrication approval.')
