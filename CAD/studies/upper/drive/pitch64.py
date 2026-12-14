"""Check the new mixed roller shapes against the legacy H12 mechanism, across pitch. Expected holds are not hidden."""
from pair_util57 import *
tagout={}
for tag,r in RADII.items():
 th=118. if tag=='Pollen'else 114.
 lower=alter(0.,169.,r,90.,0.,16.,7.2)
 upper=alter(7.,200.,r,th,45.,24.,8.0)
 moving=[(f'{tier}/{s}/{k}',g)for tier,J in (('first',lower),('second',upper))for s,a in J.items()for k,g in a.items()if k in ('wheel','axle','brg')]
 result={}
 for pp in np.arange(-20.,20.1,2.):
  sd=scene(v,tag,pitch=pp)
  q=atlas({n:g for n,g in sd.items()if n.startswith('H/')and not stock_parts(n)},[-100,-104,152],[102,104,254])
  deficits={}
  for k,(g,B) in moving:
   for n,p,o in q:
    if sep(B,p)>2.:continue
    h=gap(g,ob(n,o))
    if h<2.:
     deficits[f'{k}/{n}']=h
  result[str(pp)]=deficits
 count={x for v0 in result.values()for x in v0}
 report={key:sum(key in v for v in result.values())for key in count}
 tagout[tag]=dict(legacy_fixtures_examined=len(q),status='Open: retaining these original H12 solids alongside the new roller pairs is not assumed',issue_count=len(report),top_blockers=sorted(report.items(),key=lambda a:-a[1]),poses=result)
 print(tag,len(report),tagout[tag]['top_blockers'][:12],flush=True)
(U/'pitch64.json').write_text(json.dumps(tagout,indent=2))
