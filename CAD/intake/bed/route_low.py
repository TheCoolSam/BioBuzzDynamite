from pathlib import Path
import importlib.util,numpy as np,json,math
D=Path(__file__).parent
f=Path('/opt/ragnar-workbench/staging/ragnar_9225_dec13/pfiles/P17/toe.py');m=importlib.util.module_from_spec(s:=importlib.util.spec_from_file_location('provenance_toe',f));s.loader.exec_module(m)
x,z=234.9382627,22
results=[]
for a in np.arange(42,75,1):
 for be in range(10,30,2):
  try: g=m.toe(xt=x,z=z,alpha=a,beta=be,r=14.415,gap=1.5,lane=22)
  except (ValueError,ZeroDivisionError):continue
  modes={}
  for n,(r,_)in m.SIZES.items():
   try:res,trace=m.test(n,g,gap=4.,dep=0.,rlo=14.415,N=1001,tail=9,trace=True)
   except ValueError:continue
   end=trace['x']<=x+1.0
   loaded=trace['ctl'][end]>0
   modes[n]=dict(peak_pickup_z=res['peak_z'],toe_start=round(g['xt'],3),nominal_retained_to_belt_crown=bool(np.all(loaded)),worst_control_margin_mm=float(trace['ctl'].min()),first=trace['x'][0],last=trace['x'][-1],hard_shaft_clear=res['shaft_clear'])
  if len(modes)==2:results.append((sum(j['nominal_retained_to_belt_crown']for j in modes.values()),min(j['worst_control_margin_mm']for j in modes.values()),float(a),float(be),modes))
results.sort(reverse=True,key=lambda t:t[:2])
(D/'route_low.json').write_text(json.dumps(results,indent=2))
print(results[:3])
