import build123d as b, json, math
from pathlib import Path
from cadbank import CACHE,box
U=Path(__file__).parent
stock=b.import_brep(str(CACHE/'2802-0004-0008.brep'))
raw=b.import_brep(str(U/'3307-4008-0010.brep'))
spro=b.Rot(-90,0,0)*(b.Pos(-37.81052,-17.00513,-34.72869)*raw)
R=8/(2*math.tan(math.pi/10))
checks=[]
for ysign in (-1,1):
 y=ysign*18.
 for side in (-1,1):
  yy=y+side*8.
  head=b.Pos(0,yy,R+2.11)*b.Rot(180,0,0)*stock
  for flip in (0.,180.):
   Q=b.Pos(0,y,0)*(b.Rot(0,0,flip)*spro)
   for phase in (0.,6.,12.,18.,24.,30.,36.):
    hit=head.intersect(b.Rot(0,phase,0)*Q)
    checks.append([ysign,side,flip,phase,sum(s.volume for s in hit.solids())if hit else 0.])
out=dict(real_stock='goBILDA 2802-0004-0008',seat_local_Z=4.31,link_holes_Y=[-8,8],mesh_bbox=box(stock).tolist(),tested=len(checks),worst=max(checks,key=lambda x:x[-1]),checks=checks,scope='OEM screw/sprocket solid overlap only. No nut, neighbors, tool, load, or full assembly. Zero does not establish clearance or a release.')
(U/'oem_fastener.json').write_text(json.dumps(out,indent=2))
print({k:v for k,v in out.items() if k!='checks'},flush=True)
