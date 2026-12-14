from pathlib import Path
import json,math
D=Path(__file__).parent
S=148 # reserve variable for physical redesign
out=[]
for r in (35.56,45.72,45.974):
 d={}
 for mode in ('vertical','forward'):
  pts=[(0,y/4)for y in range(760,930)] if mode=='vertical' else [(x/4,219.+.88*(x/4-7))for x in range(29,89)]
  vals=[]
  for x,z in pts:
   ux=x-7;uz=z-219
   axial=(-.66*ux+.75*uz)/math.hypot(.66,.75)
   along=(.75*ux+.66*uz)/math.hypot(.66,.75)
   # Envelope distance to receiver cylindrical side or end edge.
   q=math.hypot(max(0,math.hypot(57,along)-24),max(0,abs(axial)-8))
   if q<r: vals.append((x,z,round(r-q,3)))
  d[mode]=[vals[0],max(vals,key=lambda z:z[-1]),vals[-1]]if vals else []
 out.append(dict(radius=r,actual_paddle_front_tangent_Z=177.,nominal_ball_center_at_turnover_Z=179.+r,feed=d,direct_Pollen_required_x_at_Z_219=90.-math.sqrt(max(0,(r+48)**2-(219-248)**2))))
(D/'contact.json').write_text(json.dumps(out,indent=2));print(out)
