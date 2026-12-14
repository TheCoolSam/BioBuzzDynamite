"""Validate recorded review coverage; no geometry is rebuilt."""
import json
from pathlib import Path
path=Path(__file__).resolve().parent
def read(p): return json.loads((path/p).read_text())
poses=read('I35-integrated-audit.json')['samples']
assert len(poses)==42 and all(sum(r['counts'].values())==956 for r in poses)
assert 0.96<min(r['lift_vs_upper']['nearest_mm']for r in poses)<0.98
top=read('I36-coupled-ball.json')['results']
assert len(top)==6 and sum(r['centers']for r in top)==53703
assert all(r['hard_flags']==r['fork_flags_after_start']==0 for r in top)
assert 0.88 < min(r['worst']['upper_hard']['gap']for r in top) < 0.89
g=read('upper34_guide_sweep.json')['results'][-1]
assert g['min_bearing_gap']>1.99999 and g['rail_before']==g['rail_after']
print('Combined review evidence checked. Not for fabrication.')
