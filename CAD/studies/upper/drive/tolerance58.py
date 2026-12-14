"""R53/R54 handoff tolerance sensitivity, separate from actual measured compliance."""
from pair_util import *
from fixed46 import sz
U=Path(__file__).parent
out={}
for tag,r0 in RADII.items():
 pts_z=np.arange(145.,158.0001,.025);vs={}
 for squeeze_fixed,sq2,move,drift in itertools.product((5.8,6.0,6.5,7.0),(6.5,7.2,7.6),(-1.0,0.,1.0),(-.5,0.,.5)):
  x=0.;z=169.
  q=alter(x,z+move,r0,90.,0.,16.,sq2)
  W=np.array([np.zeros(len(pts_z)),np.zeros(len(pts_z)),pts_z]).T
  cov=cP(r0,q,W,16.)
  rad=14.415
  # Fixed throat stack is measured from top surface; geometric backlash/tread loss applied.
  R=r0-.5+rad-np.hypot(r0-squeeze_fixed+1.5+rad,np.maximum(0,pts_z-(134.585+drift)))
  K=np.where(np.minimum(R,cov)>=1.5)[0]
  touch=float(pts_z[K[-1]]-pts_z[K[0]])if len(K)else 0.
  v_d=169+move-16-(149+drift)
  # Core reserve at maximum engagement.
  core=r0+16-sq2-6-r0
  f=(squeeze_fixed,sq2,move,drift)
  vs[str(f)]=dict(ball_contact_span_mm=touch,nominal_vertical_solid_separation_mm=v_d,core_radius_budget_mm=core)
 out[tag]=vs
exact={n:out[n][str((6.5,7.2,0.,0.))]for n in out}
corners={n:dict(overlap_zero=sum(m['ball_contact_span_mm']<.05 for m in out[n].values()),overlap_ge_1p5=sum(m['ball_contact_span_mm']>=1.5 for m in out[n].values()),minimum_solid=min(m['nominal_vertical_solid_separation_mm']for m in out[n].values()),count=len(out[n]))for n in out}
print('nominal',exact,'all permissive tolerance combinations',corners,flush=True)
(U/'tolerance58.json').write_text(json.dumps(dict(nominal=exact,corners=corners,raw=out),indent=2))
