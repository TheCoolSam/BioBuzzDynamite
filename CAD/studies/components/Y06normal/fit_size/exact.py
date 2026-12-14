from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'ragnar_path_dec13/P10'))
from layout import *
import json
p=Path(__file__).parent
s=get('2106-4008-4320')
for i,x in enumerate(s.solids()):print('shaft',i,bounds(x,True),x.volume,flush=True)
sg=sorted(s.solids(),key=lambda q:-q.volume)
clip=mv(sg[1],Y(30));shaft=mv(sg[0],Y(30))
out={}
for n,d,y,q in [('W0clip',208.25,0,'clip'),('W0clipnew',208.25,3.5,'clip'),('W0',208.25,3.5,'shaft'),('F1',-150.5,3.5,'shaft')]:
 a=mv(clip if q=='clip'else shaft,T(0,-y,0));b0=mv(get('3417-4008-0016'),T(0,-d,0)*X(-90))
 V=[abs(common(a,r))for r in b0.solids()];out[n]=dict(V=V,min=dist(a,b0));print(n,out[n],flush=True)
for angle in (0,30,60,90):
 a=mv(sg[0],T(0,-3.5,0)*Y(angle));b0=mv(get('3417-4008-0016'),T(0,-208.25,0)*X(-90))
 V=[abs(common(a,r))for r in b0.solids()];out[str(angle)]=dict(V=V,min=dist(a,b0));print(angle,out[str(angle)],flush=True)
(p/'true.json').write_text(json.dumps(out,indent=1))
