"""Test preserving Z14 by moving two lower guard-only rails per side upward without changing slide and guard plate edges."""
from pull import *
import stages
def run():
 overlay.combine(e)
 fixtures=[o for o in e.keys('K')if o.startswith(('K_RailL0','K_RailR0','K_RailL2','K_RailR2'))]
 assert len(fixtures)==20
 results={}
 for dz in [2.,3.,4.]:
  rows={}
  for f in fixtures:
   lo,hi=e.bounds(f)+[0,0,dz]
   p=rotated(f,T(z=dz))
   distances=[]
   for t in e.keys('KYPH'):
    if t in fixtures or t.startswith(('K_Inner','K_Guard')):continue
    a,b=e.bounds(t)
    if min(np.minimum(b,hi)-np.maximum(a,lo))< -10.:continue
    d=e.dist(p,e.item(t))
    distances.append((d,t))
   rows[f]=sorted(distances)[:8]
  results[dz]=rows
  print(dz,sorted((v[0][0],n,v[0][1]) for n,v in rows.items()if v)[:10],flush=True)
 Path('raise_rails.json').write_text(json.dumps(results,indent=1))
if __name__=='__main__':run()
