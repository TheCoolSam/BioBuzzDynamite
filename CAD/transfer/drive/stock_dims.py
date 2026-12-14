import build123d as b
from cadbank import box,CACHE
for key in ('5203-2402-0019','3417-4008-0016','1201-0043-0002','1611-0514-4008'):
 a=b.import_brep(str(CACHE/(key+'.brep')))
 print(key,len(a.solids()),box(a),flush=True)
 for i,s in enumerate(sorted(a.solids(),key=lambda x:-x.volume)[:6]):print(i,round(s.volume,2),box(s).round(4).tolist())
