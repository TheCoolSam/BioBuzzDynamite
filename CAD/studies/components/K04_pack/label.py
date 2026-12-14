"""Resolve supplier solids back to the OEM assembly labels using import tree and counts."""
import json,os
from pathlib import Path
from build123d import import_step
import numpy as np
from variant import k
def collect(s,prior=()):
 tag=prior+(s.label,)
 if not s.children:
  return [tag for i in s.solids()]
 a=[]
 for c in s.children:a+=collect(c,tag)
 return a
res={}
for side,items in json.load(open('hub.json')).items():
 sku='3213-3606-0002'+('_2'if side=='FR'else'')
 path=Path(os.getenv('K_REPLAY','/tmp/rgn_k03/verified'))/'assets'/(sku+'.step')
 if not path.is_file():path=k.original/(sku+'.step')
 a=import_step(path)
 seq=collect(a)
 print(side,len(a.solids()),len(seq),len(a.children),flush=True)
 assert len(seq)==len(a.solids())
 res[side]=[dict(wheel=q['wheel'],label=seq[q['wheel']],volume=q['volume'])for q in items]
 for q in items:print(q['wheel'],seq[q['wheel']],flush=True)
Path('labels.json').write_text(json.dumps(res,indent=1))
