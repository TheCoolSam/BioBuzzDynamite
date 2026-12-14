"""Opposite-side lateral fence only for the one-sided R74 inlet. Matched OTS roller pairs still handle transport."""
from cad73 import *
U=Path(__file__).parent
J=json.loads((U/'cad74.json').read_text())
out={}
for tag,r in RADII.items():
 T=118. if tag=='Pollen'else 114.;moving=parts(r,T)
 frame=scene(v,tag)
 Q=atlas({n:g for n,g in frame.items()if stock_parts(n)},[-14,-62,169],[65,-20,238])
 candidates=[]
 for x,z,L,H,sq in itertools.product(np.arange(5.,31.,5.),(189.,194.,199.,204.,209.,214.),(8.,12.,16.),(18.,26.,34.),(1.,2.,3.)):
  y=-(r+sq+1.5)
  R=box([x,y,z],[L,3.,H])
  # Rounded fence that only sees side drift. No shoe in drive plane. Validate endpoints against actual frame.
  w=min([(gap(R[0],g),k)for k,(g,B) in moving if sep(B,R[1])<7]+[score(R,Q)])
  if w[0]<2:continue
  PP=J[tag]['picked']['path']
  p=[o for o in PP if z-H/2<=o[1]<=z+H/2 and x-L/2<=o[0]<=x+L/2]
  # What part of the actual upper-feed path sees its full side face?
  if len(p)<3:continue
  v0=dict(x=x,z=z,width=L,height=H,insideY=-(r+sq),margin=w,covered_endpoints=[p[0],p[-1]],covered=len(p))
  candidates.append(v0)
 candidates.sort(key=lambda a:(-a['covered'],-a['margin'][0],a['height'],a['width']))
 print(tag,'options',len(candidates),candidates[:4],flush=True)
 out[tag]=candidates[:80]
(U/'lateral76.json').write_text(json.dumps(out,indent=2))
