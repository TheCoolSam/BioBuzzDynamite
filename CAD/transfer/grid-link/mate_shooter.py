"""Exact modeled paddle vs R102 stock wheel envelopes at all yaw before/through turnover."""
from pathlib import Path
from rig import *
import numpy as np, json, math, build123d as b
D=Path(__file__).parent
segment=(D/'grid_paddle.py').read_text()
q={'b':b}
exec(segment[segment.index('def bx('):segment.index('parts=[solid]')],q)
paddle=q['solid']
OLD=Path('/opt/ragnar-workbench/staging/ragnar_shooter_fix')
def shape(s):
 vv,ff,_=mesh(s,.30,.47)
 M=fcl.BVHModel();M.beginModel(len(ff),len(vv));M.addSubModel(vv.astype(float),ff);M.endModel()
 return M,vv
body,V=shape(paddle);out={};X0=-39.5;Y0=0.;A=8/(2*math.tan(math.pi/10))
for mode in ('Pollen','Nectar'):
 ss=b.import_brep(str(OLD/f'R102-{mode}-SHORTCAP-HOLD.brep'));watch=[]
 for j,g in enumerate(ss.solids()):
  B=box(g);M,v=shape(g)
  watch.append((str(j),M,v))
 yawset=np.arange(-145.,145.1,5.)
 groups={}
 for y in yawset:
  t=Z(y)
  groups[float(y)]=[(n,fcl.CollisionObject(m,Ftr(t)),bb(points(v,t)))for n,m,v in watch]
 R=35.56 if mode=='Pollen'else 45.974
 rows=[]
 for Z0 in (173.,181.,189.):
  q=[]
  for z in np.arange(Z0-16.,Z0+.001,2.):
   q.append(('straight',float(z),[X0+A,0.,z],0.))
  for theta in range(0,181,5):
   a=np.radians(theta)
   q.append(('wrap',float(theta),[X0+A*np.cos(a),0.,Z0+A*np.sin(a)],float(theta)))
  nearest=(15.,None,None,None);first=None;hits=0;tested=0;spots=[]
  for n,k,p,t in q:
   # Local X forward datum maps down on the front leg (thus Z outward).
   frame=T(*p)@Yrot(90.-t)
   a=fcl.CollisionObject(body,Ftr(frame));bb0=bb(points(V,frame))
   dists=[]
   for y,G in groups.items():
    for i,o,B in G:
     if sep(bb0,B)>=15:continue
     d=gap(a,o);tested+=1
     if d<0:
      hits+=1
      if first is None:first=(n,k,y,i)
     rr=(float(d),n,k,float(y),i);dists.append(rr)
     if d<nearest[0]:nearest=rr
   if dists:spots.append(min(dists))
  rows.append(dict(shaft_Z=Z0,first_P_or_N_ball_center_upper_flat_Z=Z0+2.5+R,first_clash=first,closest=nearest,mesh_pair_checks=tested,clash_pair_count=hits,per_pose_nearest=spots))
 out[mode]=rows
(U:=D/'mate_shooter.json').write_text(json.dumps(out,indent=1))
print([(m,[(r['shaft_Z'],r['first_clash'],r['closest'],r['mesh_pair_checks'])for r in v])for m,v in out.items()],flush=True)
